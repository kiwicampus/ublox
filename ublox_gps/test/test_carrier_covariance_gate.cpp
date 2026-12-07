#include <gtest/gtest.h>

#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <ublox_gps/carrier_covariance_gate.hpp>

using sensor_msgs::msg::NavSatFix;
using ublox_node::CarrierCovarianceGate;

namespace {

// NAV-PVT flags seen on the field: gnssFixOK + diffSoln (+ carrSoln in bits 6-7)
constexpr uint8_t kFlagsNoRtk = 0x03;
constexpr uint8_t kFlagsFloat = 0x43;  // 67
constexpr uint8_t kFlagsFixed = 0x83;  // 131

NavSatFix fixWithSigma(double sigma_h, double sigma_v) {
  NavSatFix f;
  f.position_covariance[0] = sigma_h * sigma_h;
  f.position_covariance[4] = sigma_h * sigma_h;
  f.position_covariance[8] = sigma_v * sigma_v;
  f.position_covariance_type = NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
  return f;
}

CarrierCovarianceGate defaultGate() { return CarrierCovarianceGate(CarrierCovarianceGate::Floors{}); }

}  // namespace

TEST(CarrierCovarianceGate, DecodesCarrSolnFromFlags) {
  EXPECT_EQ(CarrierCovarianceGate::carrSoln(kFlagsNoRtk), CarrierCovarianceGate::kNone);
  EXPECT_EQ(CarrierCovarianceGate::carrSoln(kFlagsFloat), CarrierCovarianceGate::kFloat);
  EXPECT_EQ(CarrierCovarianceGate::carrSoln(kFlagsFixed), CarrierCovarianceGate::kFixed);
  // Reserved value 3 is treated as no RTK
  EXPECT_EQ(CarrierCovarianceGate::carrSoln(0xC3), CarrierCovarianceGate::kNone);
}

TEST(CarrierCovarianceGate, FloatWithCentimetreHaccIsRaisedToFloatFloor) {
  // Bronx sample: FLOAT reported with sigma_h 1.9 cm
  auto fix = fixWithSigma(0.019, 0.017);
  EXPECT_EQ(defaultGate().apply(kFlagsFloat, fix), CarrierCovarianceGate::kFloat);
  EXPECT_DOUBLE_EQ(fix.position_covariance[0], 0.5 * 0.5);
  EXPECT_DOUBLE_EQ(fix.position_covariance[4], 0.5 * 0.5);
  EXPECT_DOUBLE_EQ(fix.position_covariance[8], 1.0 * 1.0);
  EXPECT_EQ(fix.position_covariance_type, NavSatFix::COVARIANCE_TYPE_APPROXIMATED);
}

TEST(CarrierCovarianceGate, FixedUsesFixedFloor) {
  auto fix = fixWithSigma(0.014, 0.012);
  EXPECT_EQ(defaultGate().apply(kFlagsFixed, fix), CarrierCovarianceGate::kFixed);
  EXPECT_DOUBLE_EQ(fix.position_covariance[0], 0.03 * 0.03);
  EXPECT_DOUBLE_EQ(fix.position_covariance[8], 0.06 * 0.06);
}

TEST(CarrierCovarianceGate, NoRtkUsesNoneFloor) {
  auto fix = fixWithSigma(0.016, 0.02);
  EXPECT_EQ(defaultGate().apply(kFlagsNoRtk, fix), CarrierCovarianceGate::kNone);
  EXPECT_DOUBLE_EQ(fix.position_covariance[0], 2.0 * 2.0);
  EXPECT_DOUBLE_EQ(fix.position_covariance[8], 4.0 * 4.0);
}

TEST(CarrierCovarianceGate, KeepsReceiverAccuracyAboveTheFloor) {
  auto fix = fixWithSigma(3.0, 5.0);
  defaultGate().apply(kFlagsNoRtk, fix);
  EXPECT_DOUBLE_EQ(fix.position_covariance[0], 9.0);
  EXPECT_DOUBLE_EQ(fix.position_covariance[8], 25.0);
}

TEST(CarrierCovarianceGate, LeavesOffDiagonalTermsUntouched) {
  auto fix = fixWithSigma(0.01, 0.01);
  fix.position_covariance[1] = 0.123;
  fix.position_covariance[3] = 0.123;
  defaultGate().apply(kFlagsFloat, fix);
  EXPECT_DOUBLE_EQ(fix.position_covariance[1], 0.123);
  EXPECT_DOUBLE_EQ(fix.position_covariance[3], 0.123);
}

TEST(CarrierCovarianceGate, UsesConfiguredFloors) {
  CarrierCovarianceGate::Floors f;
  f.fixed_h = 0.15;
  f.float_h = 0.8;
  f.none_h = 3.0;
  f.vertical_multiplier = 1.5;
  CarrierCovarianceGate gate(f);
  auto fix = fixWithSigma(0.014, 0.012);
  gate.apply(kFlagsFixed, fix);
  EXPECT_DOUBLE_EQ(fix.position_covariance[0], 0.15 * 0.15);
  EXPECT_DOUBLE_EQ(fix.position_covariance[8], 0.225 * 0.225);
}
