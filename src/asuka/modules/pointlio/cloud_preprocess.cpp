// Port of Point-LIO src/preprocess.cpp, live handlers only (see the header for scope notes).

#include <asuka/modules/pointlio/cloud_preprocess.hpp>

#include <cmath>

#include <asuka/utility/config.hpp>
#include <asuka/utility/logging.hpp>

namespace asuka {
namespace pointlio {

CloudPreprocess::CloudPreprocess() {
  logger = create_module_logger("preprocess");

  const Config config = load_config("config_odometry");
  point_filter_num = std::max(1, config.param<int>("preprocess", "point_filter_num", 2));
  N_SCANS = config.param<int>("preprocess", "scan_line", 6);
  SCAN_RATE = config.param<int>("preprocess", "scan_rate", 10);
  time_unit = config.param<int>("preprocess", "timestamp_unit", 1);
  blind = config.param<double>("preprocess", "blind", 1.0);

  switch (time_unit) {
    case SEC:
      time_unit_scale = 1.e3f;
      break;
    case MS:
      time_unit_scale = 1.f;
      break;
    case US:
      time_unit_scale = 1.e-3f;
      break;
    case NS:
      time_unit_scale = 1.e-6f;
      break;
    default:
      time_unit_scale = 1.f;
      break;
  }

  logger->debug(
    "pointlio::CloudPreprocess: blind={} scans={} filter_num={} time_unit={}",
    blind,
    N_SCANS,
    point_filter_num,
    time_unit);
}

PointCloudT::Ptr CloudPreprocess::preprocess(double stamp, const pcl::PointCloud<LivoxCustomPoint>::ConstPtr& raw) {
  (void)stamp;
  avia_handler(raw);
  PointCloudT::Ptr out(new PointCloudT());
  *out = pl_surf;
  return out;
}

PointCloudT::Ptr CloudPreprocess::preprocess(double stamp, const pcl::PointCloud<LivoxPoint>::ConstPtr& raw) {
  (void)stamp;
  avia_handler_livox_point(raw);
  PointCloudT::Ptr out(new PointCloudT());
  *out = pl_surf;
  return out;
}

PointCloudT::Ptr CloudPreprocess::preprocess(double stamp, const pcl::PointCloud<RobosensePoint>::ConstPtr& raw) {
  (void)stamp;
  hesai_handler(raw);
  PointCloudT::Ptr out(new PointCloudT());
  *out = pl_surf;
  return out;
}

void CloudPreprocess::avia_handler(const pcl::PointCloud<LivoxCustomPoint>::ConstPtr& msg) {
  pl_surf.clear();
  pl_full.clear();
  const int plsize = static_cast<int>(msg->size());

  pl_surf.reserve(plsize);
  pl_full.resize(plsize);

  uint valid_num = 0;

  for (int i = 1; i < plsize; i++) {
    const LivoxCustomPoint& p = msg->points[i];
    if ((p.line < N_SCANS) && ((p.tag & 0x30) == 0x10 || (p.tag & 0x30) == 0x00)) {
      valid_num++;
      if (valid_num % point_filter_num == 0) {
        pl_full[i].x = p.x;
        pl_full[i].y = p.y;
        pl_full[i].z = p.z;
        pl_full[i].intensity = p.intensity;
        pl_full[i].curvature = p.offset_time / float(1000000);  // per-point time, ms

        const double dist = pl_full[i].x * pl_full[i].x + pl_full[i].y * pl_full[i].y + pl_full[i].z * pl_full[i].z;
        if (dist < blind * blind || dist > det_range * det_range) continue;
        if (((fabs(pl_full[i].x - pl_full[i - 1].x) > 1e-7) || (fabs(pl_full[i].y - pl_full[i - 1].y) > 1e-7) ||
             (fabs(pl_full[i].z - pl_full[i - 1].z) > 1e-7))) {
          pl_surf.push_back(pl_full[i]);
        }
      }
    }
  }
}

void CloudPreprocess::avia_handler_livox_point(const pcl::PointCloud<LivoxPoint>::ConstPtr& raw) {
  // The avia algorithm on the PointCloud2 livox layout. Per-point ns offsets are derived from the
  // absolute timestamps (integer multiples of the sensor's 256 ns tick on the reference bags):
  // offset_time := (int64)timestamp - (int64)first_point_timestamp, then the same uint32/float
  // division as the CustomMsg path, so both input formats yield identical curvature values.
  pl_surf.clear();
  pl_full.clear();
  const int plsize = static_cast<int>(raw->size());
  if (plsize < 2) return;

  const std::int64_t timebase = static_cast<std::int64_t>(std::llround(raw->points[0].timestamp));

  pl_surf.reserve(plsize);
  pl_full.resize(plsize);

  uint valid_num = 0;

  for (int i = 1; i < plsize; i++) {
    const LivoxPoint& p = raw->points[i];
    if ((p.line < N_SCANS) && ((p.tag & 0x30) == 0x10 || (p.tag & 0x30) == 0x00)) {
      valid_num++;
      if (valid_num % point_filter_num == 0) {
        const std::int64_t offset = static_cast<std::int64_t>(std::llround(p.timestamp)) - timebase;
        pl_full[i].x = p.x;
        pl_full[i].y = p.y;
        pl_full[i].z = p.z;
        pl_full[i].intensity = p.intensity;
        pl_full[i].curvature = static_cast<std::uint32_t>(offset) / float(1000000);  // per-point time, ms

        const double dist = pl_full[i].x * pl_full[i].x + pl_full[i].y * pl_full[i].y + pl_full[i].z * pl_full[i].z;
        if (dist < blind * blind || dist > det_range * det_range) continue;
        if (((fabs(pl_full[i].x - pl_full[i - 1].x) > 1e-7) || (fabs(pl_full[i].y - pl_full[i - 1].y) > 1e-7) ||
             (fabs(pl_full[i].z - pl_full[i - 1].z) > 1e-7))) {
          pl_surf.push_back(pl_full[i]);
        }
      }
    }
  }
}

void CloudPreprocess::hesai_handler(const pcl::PointCloud<RobosensePoint>::ConstPtr& msg) {
  // Verbatim hesai_handler; on asuka's robosense contract (uint16 ring + double timestamp in ns)
  // it doubles as the robosense path. The ring bound check below only rejects values the upstream
  // code would have read out of bounds (is_first[layer] with a N_SCANS-sized buffer).
  pl_surf.clear();
  const int plsize = static_cast<int>(msg->size());
  if (plsize == 0) return;
  pl_surf.reserve(plsize);

  /*** These variables only works when no point timestamps given ***/
  const double omega_l = 0.361 * SCAN_RATE;  // scan angular velocity
  std::vector<bool> is_first(N_SCANS, true);
  std::vector<double> yaw_fp(N_SCANS, 0.0);    // yaw of first scan point
  std::vector<float> yaw_last(N_SCANS, 0.0);   // yaw of last scan point
  std::vector<float> time_last(N_SCANS, 0.0);  // last offset time
  /*****************************************************************/

  if (msg->points[plsize - 1].timestamp > 0) {
    // given_offset_time = true: per-point timestamps are used as-is, no fallback model.
  } else {
    // The fallback yaw search writes yaw_end but never uses it upstream; kept out.
  }
  const bool given_offset_time = msg->points[plsize - 1].timestamp > 0;

  const double time_head = msg->points[0].timestamp;

  for (int i = 0; i < plsize; i++) {
    const RobosensePoint& p = msg->points[i];
    PointType added_pt;
    // upstream zeroes the PointXYZINormal normal fields; asuka PointT has none
    added_pt.x = p.x;
    added_pt.y = p.y;
    added_pt.z = p.z;
    added_pt.intensity = p.intensity;
    added_pt.curvature = (p.timestamp - time_head) * time_unit_scale;  // ms
    if (!given_offset_time) {
      const int layer = p.ring;
      if (layer < 0 || layer >= N_SCANS) continue;  // upstream reads is_first[layer] unguarded here
      const double yaw_angle = atan2(added_pt.y, added_pt.x) * 57.2957;

      if (is_first[layer]) {
        yaw_fp[layer] = yaw_angle;
        is_first[layer] = false;
        added_pt.curvature = 0.0;
        yaw_last[layer] = yaw_angle;
        time_last[layer] = added_pt.curvature;
        continue;
      }

      // compute offset time
      if (yaw_angle <= yaw_fp[layer]) {
        added_pt.curvature = (yaw_fp[layer] - yaw_angle) / omega_l;
      } else {
        added_pt.curvature = (yaw_fp[layer] - yaw_angle + 360.0) / omega_l;
      }

      if (added_pt.curvature < time_last[layer]) added_pt.curvature += 360.0 / omega_l;

      yaw_last[layer] = yaw_angle;
      time_last[layer] = added_pt.curvature;
    }

    if (i % point_filter_num == 0 && !std::isnan(added_pt.x) && !std::isnan(added_pt.y) && !std::isnan(added_pt.z)) {
      if (
        added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z > (blind * blind) &&
        added_pt.x * added_pt.x + added_pt.y * added_pt.y + added_pt.z * added_pt.z < (det_range * det_range)) {
        pl_surf.points.push_back(added_pt);
      }
    }
  }
}

}  // namespace pointlio
}  // namespace asuka
