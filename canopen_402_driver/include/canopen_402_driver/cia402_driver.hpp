//    Copyright 2023 Christoph Hellmann Santos
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
//

#ifndef CANOPEN_402_DRIVER__402_DRIVER_HPP_
#define CANOPEN_402_DRIVER__402_DRIVER_HPP_
#include "canopen_402_driver/node_interfaces/node_canopen_402_driver.hpp"
#include "canopen_core/driver_node.hpp"

namespace ros2_canopen
{
/**
 * @brief Abstract Class for a CANopen Device Node
 *
 * This class provides the base functionality for creating a
 * CANopen device node. It provides callbacks for nmt and rpdo.
 */
class Cia402Driver : public ros2_canopen::CanopenDriver
{
  std::shared_ptr<node_interfaces::NodeCanopen402Driver<rclcpp::Node>> node_canopen_402_driver_;

public:
  Cia402Driver(rclcpp::NodeOptions node_options = rclcpp::NodeOptions());

  virtual bool reset_node_nmt_command()
  {
    return node_canopen_402_driver_->reset_node_nmt_command();
  }

  virtual bool start_node_nmt_command()
  {
    return node_canopen_402_driver_->start_node_nmt_command();
  }

  virtual bool tpdo_transmit(ros2_canopen::COData& data)
  {
    return node_canopen_402_driver_->tpdo_transmit(data);
  }

  virtual bool sdo_write(ros2_canopen::COData& data)
  {
    return node_canopen_402_driver_->sdo_write(data);
  }

  // Reports what the RPDO watchdog sees, so it shows up in the device diagnostics.
  void set_motor_motion_status(uint8_t channel, const std::string& status, bool error)
  {
    node_canopen_402_driver_->set_motor_motion_status(channel, status, error);
  }

  virtual bool sdo_read(ros2_canopen::COData& data)
  {
    return node_canopen_402_driver_->sdo_read(data);
  }

  bool get_configured_pdo_cob_id(uint16_t index, uint32_t& value)
  {
    return node_canopen_402_driver_->get_configured_pdo_cob_id(index, value);
  }

  void register_nmt_state_cb(std::function<void(canopen::NmtState, uint8_t)> nmt_state_cb)
  {
    node_canopen_402_driver_->register_nmt_state_cb(nmt_state_cb);
  }

  void register_rpdo_cb(std::function<void(COData, uint8_t)> rpdo_cb)
  {
    node_canopen_402_driver_->register_rpdo_cb(rpdo_cb);
  }

  double get_speed(uint8_t channel)
  {
    return node_canopen_402_driver_->get_speed(channel);
  }

  double get_position(uint8_t channel)
  {
    return node_canopen_402_driver_->get_position(channel);
  }

  bool set_target(uint8_t channel, double target)
  {
    return node_canopen_402_driver_->set_target(channel, target);
  }

  bool init_motor(uint8_t channel)
  {
    return node_canopen_402_driver_->init_motor(channel);
  }

  bool recover_motor(uint8_t channel)
  {
    return node_canopen_402_driver_->recover_motor(channel);
  }

  bool is_motor_faulty(uint8_t channel)
  {
    return node_canopen_402_driver_->is_motor_faulty(channel);
  }

  bool is_motor_initialized(uint8_t channel)
  {
    return node_canopen_402_driver_->is_motor_initialized(channel);
  }

  bool has_motor_communication_failure(uint8_t channel)
  {
    return node_canopen_402_driver_->has_motor_communication_failure(channel);
  }

  std::string get_motor_last_error(uint8_t channel)
  {
    return node_canopen_402_driver_->get_motor_last_error(channel);
  }

  bool is_motor_halted(uint8_t channel)
  {
    return node_canopen_402_driver_->is_motor_halted(channel);
  }

  bool halt_motor(uint8_t channel)
  {
    return node_canopen_402_driver_->halt_motor(channel);
  }

  uint16_t get_mode(uint8_t channel)
  {
    return node_canopen_402_driver_->get_mode(channel);
  }

  bool set_operation_mode(uint8_t channel, uint16_t mode)
  {
    return node_canopen_402_driver_->set_operation_mode(channel, mode);
  }

  bool set_default_operation_mode(uint8_t channel)
  {
    return node_canopen_402_driver_->set_default_operation_mode(channel);
  }

  const std::vector<uint8_t>& get_available_motor_channels()
  {
    return node_canopen_402_driver_->get_available_motor_channels();
  }

  const std::string& get_motor_joint_name(uint8_t channel)
  {
    return node_canopen_402_driver_->get_motor_joint_name(channel);
  }

  bool is_homing_enabled(uint8_t channel)
  {
    return node_canopen_402_driver_->is_homing_enabled(channel);
  }

  double get_homing_fast_speed(uint8_t channel)
  {
    return node_canopen_402_driver_->get_homing_fast_speed(channel);
  }

  double get_homing_slow_speed(uint8_t channel)
  {
    return node_canopen_402_driver_->get_homing_slow_speed(channel);
  }

  double get_homing_backoff_speed(uint8_t channel)
  {
    return node_canopen_402_driver_->get_homing_backoff_speed(channel);
  }

  double get_homing_backoff_time(uint8_t channel)
  {
    return node_canopen_402_driver_->get_homing_backoff_time(channel);
  }

  double get_home_offset(uint8_t channel)
  {
    return node_canopen_402_driver_->get_home_offset(channel);
  }

  uint16_t get_home_switch_index(uint8_t channel)
  {
    return node_canopen_402_driver_->get_home_switch_index(channel);
  }

  uint8_t get_home_switch_subindex(uint8_t channel)
  {
    return node_canopen_402_driver_->get_home_switch_subindex(channel);
  }

  int32_t get_home_switch_active_value(uint8_t channel)
  {
    return node_canopen_402_driver_->get_home_switch_active_value(channel);
  }

  double get_home_max_travel(uint8_t channel)
  {
    return node_canopen_402_driver_->get_home_max_travel(channel);
  }

  double get_homing_timeout(uint8_t channel)
  {
    return node_canopen_402_driver_->get_homing_timeout(channel);
  }

  bool is_home_switch_triggered(uint8_t channel, bool& triggered)
  {
    return node_canopen_402_driver_->is_home_switch_triggered(channel, triggered);
  }
};
}  // namespace ros2_canopen

#endif  // CANOPEN_402_DRIVER__CANOPEN_402_DRIVER_HPP_
