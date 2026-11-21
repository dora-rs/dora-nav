// super_lio_dora: ROS-free stand-in for Super-LIO's ROSWrapper. The vendored core (core/super_lio) only calls
// setESKF, sync_measure, pub_odom and pub_cloud_world; everything ROS-specific stays out of the core.
#ifndef SUPER_LIO_DORA_DATA_WRAPPER_H_
#define SUPER_LIO_DORA_DATA_WRAPPER_H_

#include <deque>
#include <memory>
#include <tuple>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

// The non-ROS includes ROSWrapper.h provided: the core relies on them transitively (e.g. GREEN/RESET from basic/logs.h).
#include "OctVoxMap/OctVoxMap.hpp"
#include "basic/Manifold.h"
#include "basic/alias.h"
#include "basic/logs.h"
#include "common/ds.h"
#include "lio/ESKF.h"
#include "lio/params.h"

namespace LI2Sup {

class DataWrapper {
 public:
  using Ptr = std::shared_ptr<DataWrapper>;

  bool sync_measure(MeasureGroup& meas);
  void setESKF(ESKF::Ptr& eskf) { eskf_ = eskf; }
  void pub_odom(const NavState& state);
  void pub_cloud_world(const BASIC::CloudPtr& pc, double time);

 private:
  ESKF::Ptr eskf_{nullptr};
};

}  // namespace LI2Sup

#endif  // SUPER_LIO_DORA_DATA_WRAPPER_H_
