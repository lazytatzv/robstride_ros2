#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>

#include "robstride_driver/protocol.hpp"

namespace robstride_driver::test
{

struct FakeMotorOptions
{
  const char * interface_name{"vcan0"};
  uint8_t motor_id{1};
  uint8_t host_id{0xfd};
};

class FakeRobStrideMotor
{
public:
  explicit FakeRobStrideMotor(FakeMotorOptions options);
  ~FakeRobStrideMotor();

  FakeRobStrideMotor(const FakeRobStrideMotor &) = delete;
  FakeRobStrideMotor & operator=(const FakeRobStrideMotor &) = delete;

  // Drop host frames for this motor only; other IDs on the bus are unaffected.
  void set_commands_enabled(bool enabled);
  void set_feedback_enabled(bool enabled);
  void set_parameter_confirmation_enabled(bool enabled);
  void set_stop_confirmation_enabled(bool enabled);
  void set_save_confirmation_enabled(bool enabled);
  void set_response_delay(std::chrono::milliseconds delay);
  // When false the motor ignores enable frames and stays in Reset mode, which
  // simulates a motor that cannot be brought back to Run mode.
  void set_enable_accepted(bool accepted);
  void report_reset();
  void report_position(double motor_position, const Limits & limits);

  uint8_t mode() const;
  uint64_t enable_count() const;
  uint64_t motion_count() const;
  uint64_t stop_count() const;
  uint64_t save_count() const;
  uint64_t watchdog_reset_count() const;
  void check_worker() const;
  bool has_parameter(uint16_t index) const;
  uint32_t parameter(uint16_t index) const;
  uint32_t saved_parameter(uint16_t index) const;
  void seed_parameter(uint16_t index, uint32_t value);
  std::optional<Frame> last_motion_frame() const;
  std::optional<std::array<uint8_t, 8>> last_save_data() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robstride_driver::test
