#pragma once

#include <chrono>
#include <cstdint>
#include <vector>

#include "robstride_driver/can_transport.hpp"
#include "robstride_driver/joint_data.hpp"

namespace robstride_driver
{

struct DriverSettings
{
  uint8_t host_id{0xfd};
  CanTransportOptions transport{};
  std::chrono::milliseconds feedback_timeout{3000};
  bool fail_on_feedback_timeout{true};
  std::chrono::milliseconds transmit_failure_timeout{1000};
  std::chrono::milliseconds recovery_timeout{500};
  std::chrono::milliseconds recovery_retry_interval{100};
  // When true a single axis that cannot be brought back to Run mode does not
  // tear the whole hardware component down.  The axis keeps retrying the
  // enable frame and is reported as degraded instead.  Fail-safe default:
  // false (the chassis is deactivated when an axis cannot be recovered).
  bool degrade_on_recovery_failure{false};
  // Log a warning when a single read cycle takes longer than this [ms].
  // The controller manager runs at 100 Hz, so a slow read cycle is the first
  // sign of a CAN or middleware stall.
  std::chrono::milliseconds read_cycle_warn_threshold{5};
  // Position following-error watchdog: when the difference between the
  // commanded and the measured joint position stays above the threshold for
  // longer than the timeout, the driver reports the axis as not tracking.
  // A steering axis that never reaches its target is the typical symptom of
  // an unset swerve zero point, a too low kp gain or a blocked wheel.
  // A threshold of 0 disables the watchdog.
  double position_following_error_threshold{0.0};
  std::chrono::milliseconds position_following_error_timeout{2000};
  // When true, activation fails if a joint is farther from its zero point
  // than `zero_position_tolerance` at activation.  An unset swerve zero
  // point otherwise only shows up later as an out-of-limits command, a Run
  // mode departure and a hardware deactivation (issue #252).
  bool fail_on_zero_position_error{false};
  bool clear_faults_on_start{true};
  bool set_zero_on_start{false};
  int stop_repetitions{3};
  std::chrono::milliseconds stop_interval{20};
  std::chrono::milliseconds stop_confirmation_timeout{300};
  std::chrono::milliseconds connection_timeout{3000};
  std::chrono::milliseconds startup_confirmation_timeout{500};
  int startup_retries{3};
};

struct DriverConfiguration
{
  DriverSettings settings;
  std::vector<JointData> joints;
};

}  // namespace robstride_driver
