#include <asuka/modules/pointlio/odometry_estimation.hpp>

extern "C" asuka::OdometryEstimation* create_odometry_estimation() {
  return new asuka::pointlio::OdometryEstimation();
}
