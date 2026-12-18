#pragma once

#include <mutex>

namespace robstride_driver
{
namespace detail
{

/// Return the process-wide `/can/tx` publish mutex when can_tx_serializer is
/// available in this workspace, or nullptr when it is not installed.
///
/// The main robot workspace ships can_tx_serializer (linked by the VESC
/// plugin) and loads it here at runtime, so this driver stays buildable
/// standalone without that workspace package.
std::mutex * can_tx_publish_mutex() noexcept;

}  // namespace detail
}  // namespace robstride_driver
