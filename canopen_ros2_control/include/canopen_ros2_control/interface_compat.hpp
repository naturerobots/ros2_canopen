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

/**
 * Compatibility layer for the hardware interface API.
 *
 * Humble and Jazzy (hardware_interface <= 4): the systems export StateInterface/CommandInterface
 * objects that point to their own double members. Nothing in this file changes that code path:
 * LegacyStateInterface/LegacyCommandInterface are the real hardware_interface types and the
 * CANOPEN_ROS2_CONTROL_MIRROR_SCOPE macro expands to nothing.
 *
 * Lyrical (hardware_interface >= 6): the pointer-based handles are removed, every interface owns
 * its value. To keep the existing system implementations unchanged, the export functions return
 * InterfaceBinding objects (same constructor arguments as the old handles). InterfaceMirror creates
 * the real handles from them and copies the values between the handles and the double members:
 *
 *  - entering the outermost read()/write(): commands that a controller changed since the last
 *    sync are copied handle -> double (unchanged ones are left alone, so values the driver
 *    callbacks wrote asynchronously are not overwritten with stale ones)
 *  - leaving the outermost read()/write(): all states and commands are copied double -> handle
 *
 * This keeps the semantics of the old shared memory as seen from the controllers, which only run
 * between read() and write() of the control loop.
 */

#ifndef CANOPEN_ROS2_CONTROL__INTERFACE_COMPAT_HPP_
#define CANOPEN_ROS2_CONTROL__INTERFACE_COMPAT_HPP_

#include <cmath>
#include <tuple>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/version.h"

#if HARDWARE_INTERFACE_VERSION_MAJOR >= 6
#define CANOPEN_ROS2_CONTROL_OWNED_HANDLES 1
// on_init(HardwareInfo) / export_*_interfaces() no longer exist in the base class
#define CANOPEN_ROS2_CONTROL_LEGACY_OVERRIDE
#else
#define CANOPEN_ROS2_CONTROL_LEGACY_OVERRIDE override
#endif

namespace canopen_ros2_control
{
#ifdef CANOPEN_ROS2_CONTROL_OWNED_HANDLES

/// Stand-in for the removed StateInterface/CommandInterface(prefix, name, double *) constructors.
struct InterfaceBinding
{
  InterfaceBinding(const std::string & prefix, const std::string & name, double * value)
  : prefix_name(prefix), interface_name(name), value_ptr(value)
  {
  }
  std::string prefix_name;
  std::string interface_name;
  double * value_ptr;
};

using LegacyStateInterface = InterfaceBinding;
using LegacyCommandInterface = InterfaceBinding;

class InterfaceMirror
{
public:
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> create_state_handles(
    const std::vector<InterfaceBinding> & bindings)
  {
    states_.clear();
    std::vector<hardware_interface::StateInterface::ConstSharedPtr> handles;
    for (const auto & binding : bindings)
    {
      auto handle = std::make_shared<hardware_interface::StateInterface>(describe(binding));
      states_.push_back({handle, binding.value_ptr});
      handles.push_back(handle);
    }
    push_states();
    return handles;
  }

  std::vector<hardware_interface::CommandInterface::SharedPtr> create_command_handles(
    const std::vector<InterfaceBinding> & bindings)
  {
    commands_.clear();
    std::vector<hardware_interface::CommandInterface::SharedPtr> handles;
    for (const auto & binding : bindings)
    {
      auto handle = std::make_shared<hardware_interface::CommandInterface>(describe(binding));
      commands_.push_back({handle, binding.value_ptr, *binding.value_ptr});
      handles.push_back(handle);
    }
    push_commands();
    return handles;
  }

  /// RAII guard for read()/write(). Only the outermost guard syncs (derived classes call the
  /// read()/write() of their base class).
  class Scope
  {
  public:
    explicit Scope(InterfaceMirror & mirror) : mirror_(mirror)
    {
      if (mirror_.depth_++ == 0)
      {
        mirror_.pull_commands();
      }
    }
    ~Scope()
    {
      if (--mirror_.depth_ == 0)
      {
        mirror_.push_states();
        mirror_.push_commands();
      }
    }
    Scope(const Scope &) = delete;
    Scope & operator=(const Scope &) = delete;

  private:
    InterfaceMirror & mirror_;
  };

private:
  struct StateEntry
  {
    hardware_interface::StateInterface::SharedPtr handle;
    double * value;
  };
  struct CommandEntry
  {
    hardware_interface::CommandInterface::SharedPtr handle;
    double * value;
    double last_synced;  // value of the handle after the last push
  };

  static hardware_interface::InterfaceDescription describe(const InterfaceBinding & binding)
  {
    hardware_interface::InterfaceInfo info;
    info.name = binding.interface_name;
    info.data_type = "double";
    return hardware_interface::InterfaceDescription(binding.prefix_name, info);
  }

  static bool same(double a, double b) { return (std::isnan(a) && std::isnan(b)) || a == b; }

  void push_states()
  {
    for (auto & entry : states_)
    {
      std::ignore = entry.handle->set_value(*entry.value);
    }
  }

  void push_commands()
  {
    for (auto & entry : commands_)
    {
      if (entry.handle->set_value(*entry.value))
      {
        entry.last_synced = *entry.value;
      }
    }
  }

  void pull_commands()
  {
    for (auto & entry : commands_)
    {
      const auto value = entry.handle->get_optional<double>();
      if (value && !same(*value, entry.last_synced))
      {
        *entry.value = *value;
        entry.last_synced = *value;
      }
    }
  }

  std::vector<StateEntry> states_;
  std::vector<CommandEntry> commands_;
  int depth_ = 0;
};

#define CANOPEN_ROS2_CONTROL_MIRROR_SCOPE(mirror) \
  canopen_ros2_control::InterfaceMirror::Scope canopen_mirror_scope_(mirror)

#else  // hardware_interface <= 4 (Humble, Jazzy)

using LegacyStateInterface = hardware_interface::StateInterface;
using LegacyCommandInterface = hardware_interface::CommandInterface;

#define CANOPEN_ROS2_CONTROL_MIRROR_SCOPE(mirror)

#endif
}  // namespace canopen_ros2_control

#endif  // CANOPEN_ROS2_CONTROL__INTERFACE_COMPAT_HPP_
