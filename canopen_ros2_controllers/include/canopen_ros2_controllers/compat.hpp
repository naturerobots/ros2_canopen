//    Licensed under the Apache License, Version 2.0 (the "License");
//    you may not use this file except in compliance with the License.
//    You may obtain a copy of the License at
//
//        http://www.apache.org/licenses/LICENSE-2.0
//
//    Unless required by applicable law or agreed to in writing, software
//    distributed under the License is distributed on an "AS IS" BASIS,
//    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//    See the License for the specific language governing permissions and
//    limitations under the License.

// Small helpers so that the controllers compile against the ros2_control / realtime_tools
// APIs of Humble, Jazzy and Lyrical.

#ifndef CANOPEN_ROS2_CONTROLLERS__COMPAT_HPP_
#define CANOPEN_ROS2_CONTROLLERS__COMPAT_HPP_

#include <optional>

#include "hardware_interface/version.h"

// Set by CMake from the realtime_tools package version.
#ifndef CANOPEN_REALTIME_TOOLS_VERSION_MAJOR
#error "CANOPEN_REALTIME_TOOLS_VERSION_MAJOR must be defined by CMake"
#endif

namespace canopen_ros2_controllers
{
namespace compat
{
/// Read a (loaned) state or command interface.
/// Humble: get_value() (always succeeds). Jazzy+: get_value() is deprecated (removed in Lyrical),
/// get_optional() returns std::nullopt if the interface lock could not be taken.
template <typename InterfaceT>
std::optional<double> get_value(const InterfaceT & interface)
{
#if HARDWARE_INTERFACE_VERSION_MAJOR >= 4
  return interface.template get_optional<double>();
#else
  return interface.get_value();
#endif
}

/// Write a loaned command interface. Returns false if the value could not be set (Jazzy+ only).
template <typename InterfaceT>
bool set_value(InterfaceT & interface, double value)
{
#if HARDWARE_INTERFACE_VERSION_MAJOR >= 4
  return interface.set_value(value);
#else
  interface.set_value(value);
  return true;
#endif
}

/// Non-blocking publish via a realtime_tools::RealtimePublisher.
/// realtime_tools >= 3 (Jazzy+) has try_publish(); trylock()/msg_/unlockAndPublish() are
/// deprecated there and removed in realtime_tools 5 (Lyrical). Humble only has the old API.
template <typename PublisherPtrT, typename MessageT>
bool try_publish(PublisherPtrT & publisher, const MessageT & msg)
{
#if CANOPEN_REALTIME_TOOLS_VERSION_MAJOR >= 3
  return publisher->try_publish(msg);
#else
  if (publisher->trylock())
  {
    publisher->msg_ = msg;
    publisher->unlockAndPublish();
    return true;
  }
  return false;
#endif
}
}  // namespace compat
}  // namespace canopen_ros2_controllers

#endif  // CANOPEN_ROS2_CONTROLLERS__COMPAT_HPP_
