#ifndef UBLOX_GPS_CARRIER_COVARIANCE_GATE_HPP
#define UBLOX_GPS_CARRIER_COVARIANCE_GATE_HPP

#include <algorithm>
#include <cstdint>

#include <sensor_msgs/msg/nav_sat_fix.hpp>

namespace ublox_node {

/**
 * @brief Floors the NavSatFix covariance according to the RTK carrier solution.
 *
 * @details The F9P hAcc/vAcc are optimistic in RTK FLOAT (~1.4 cm, same as FIXED)
 * and NavSatFix.status cannot tell FLOAT from no-RTK (both are STATUS_FIX). This
 * gate reads carrSoln from the NAV-PVT flags of the same epoch and raises each
 * diagonal variance to at least floor^2 for that solution type. A receiver
 * accuracy larger than the floor is kept as is.
 *
 * Header-only and free of ROS node state so it can be unit tested in isolation.
 * Only built when covariance_gate.enable is true, to publish /fix_gated.
 */
class CarrierCovarianceGate {
 public:
  //! NAV-PVT flags carrSoln values (bits 6-7)
  enum CarrSoln : uint8_t { kNone = 0, kFloat = 1, kFixed = 2 };

  struct Floors {
    double fixed_h{0.03};    //!< sigma_h floor [m] with RTK FIXED
    double float_h{0.5};     //!< sigma_h floor [m] with RTK FLOAT
    double none_h{2.0};      //!< sigma_h floor [m] without RTK
    double vertical_multiplier{2.0};  //!< sigma_v floor = sigma_h floor * this
  };

  explicit CarrierCovarianceGate(const Floors & floors) : floors_(floors) {}

  //! carrSoln from NAV-PVT flags (0 none, 1 float, 2 fixed; 3 is reserved -> none)
  static uint8_t carrSoln(uint8_t flags) {
    const uint8_t c = (flags >> 6) & 0x03;
    return c > kFixed ? static_cast<uint8_t>(kNone) : c;
  }

  //! Horizontal sigma floor [m] for a given carrSoln
  double horizontalFloor(uint8_t carr_soln) const {
    switch (carr_soln) {
      case kFixed: return floors_.fixed_h;
      case kFloat: return floors_.float_h;
      default: return floors_.none_h;
    }
  }

  /**
   * @brief Raise the diagonal of fix.position_covariance to the floor of carr_soln.
   * @return the carrSoln used
   */
  uint8_t apply(uint8_t navpvt_flags, sensor_msgs::msg::NavSatFix & fix) const {
    const uint8_t carr = carrSoln(navpvt_flags);
    const double floor_h = horizontalFloor(carr);
    const double floor_v = floor_h * floors_.vertical_multiplier;
    auto & c = fix.position_covariance;
    c[0] = std::max(c[0], floor_h * floor_h);
    c[4] = std::max(c[4], floor_h * floor_h);
    c[8] = std::max(c[8], floor_v * floor_v);
    fix.position_covariance_type =
        sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_APPROXIMATED;
    return carr;
  }

  const Floors & floors() const { return floors_; }

 private:
  Floors floors_;
};

}  // namespace ublox_node

#endif  // UBLOX_GPS_CARRIER_COVARIANCE_GATE_HPP
