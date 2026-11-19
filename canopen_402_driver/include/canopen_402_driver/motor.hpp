//    Copyright 2023 Christoph Hellmann Santos
//    Copyright 2014-2022 Authors of ros_canopen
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

#ifndef MOTOR_HPP
#define MOTOR_HPP

#include <algorithm>
#include <atomic>
#include <bitset>
#include <condition_variable>
#include <functional>
#include <iostream>
#include <limits>
#include <mutex>
#include <thread>
#include "rclcpp/rclcpp.hpp"

#include "canopen_402_driver/default_homing_mode.hpp"
#include "canopen_402_driver/mode_forward_helper.hpp"
#include "canopen_402_driver/profiled_position_mode.hpp"
#include "canopen_base_driver/diagnostic_collector.hpp"
#include "canopen_base_driver/lely_driver_bridge.hpp"
#include "canopen_base_driver/value_conversion.hpp"

namespace ros2_canopen
{
// Modes of operation for Channel 1
typedef ModeForwardHelper<MotorBase::Profiled_Velocity, int32_t, 0x60FF, 0, 0> ProfiledVelocityMode1;
typedef ModeForwardHelper<MotorBase::Profiled_Torque, int16_t, 0x6071, 0, 0> ProfiledTorqueMode1;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Position, int32_t, 0x607A, 0, 0> CyclicSynchronousPositionMode1;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Velocity, int32_t, 0x60FF, 0, 0> CyclicSynchronousVelocityMode1;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Torque, int16_t, 0x6071, 0, 0> CyclicSynchronousTorqueMode1;
typedef ModeForwardHelper<MotorBase::Velocity, int16_t, 0x6042, 0,
                          (1 << Command402::CW_Operation_mode_specific0) |
                              (1 << Command402::CW_Operation_mode_specific1) |
                              (1 << Command402::CW_Operation_mode_specific2)>
    VelocityMode1;
typedef ModeForwardHelper<MotorBase::Interpolated_Position, int32_t, 0x60C1, 0x01,
                          (1 << Command402::CW_Operation_mode_specific0)>
    InterpolatedPositionMode1;

// Modes of operation for Channel 2
typedef ModeForwardHelper<MotorBase::Profiled_Velocity, int32_t, 0x68FF, 0, 0> ProfiledVelocityMode2;
typedef ModeForwardHelper<MotorBase::Profiled_Torque, int16_t, 0x6871, 0, 0> ProfiledTorqueMode2;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Position, int32_t, 0x687A, 0, 0> CyclicSynchronousPositionMode2;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Velocity, int32_t, 0x68FF, 0, 0> CyclicSynchronousVelocityMode2;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Torque, int16_t, 0x6871, 0, 0> CyclicSynchronousTorqueMode2;
typedef ModeForwardHelper<MotorBase::Velocity, int16_t, 0x6842, 0,
                          (1 << Command402::CW_Operation_mode_specific0) |
                              (1 << Command402::CW_Operation_mode_specific1) |
                              (1 << Command402::CW_Operation_mode_specific2)>
    VelocityMode2;
typedef ModeForwardHelper<MotorBase::Interpolated_Position, int32_t, 0x68C1, 0x01,
                          (1 << Command402::CW_Operation_mode_specific0)>
    InterpolatedPositionMode2;

// Modes of operation for Channel 3
typedef ModeForwardHelper<MotorBase::Profiled_Velocity, int32_t, 0x70FF, 0, 0> ProfiledVelocityMode3;
typedef ModeForwardHelper<MotorBase::Profiled_Torque, int16_t, 0x7071, 0, 0> ProfiledTorqueMode3;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Position, int32_t, 0x707A, 0, 0> CyclicSynchronousPositionMode3;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Velocity, int32_t, 0x70FF, 0, 0> CyclicSynchronousVelocityMode3;
typedef ModeForwardHelper<MotorBase::Cyclic_Synchronous_Torque, int16_t, 0x7071, 0, 0> CyclicSynchronousTorqueMode3;
typedef ModeForwardHelper<MotorBase::Velocity, int16_t, 0x7042, 0,
                          (1 << Command402::CW_Operation_mode_specific0) |
                              (1 << Command402::CW_Operation_mode_specific1) |
                              (1 << Command402::CW_Operation_mode_specific2)>
    VelocityMode3;
typedef ModeForwardHelper<MotorBase::Interpolated_Position, int32_t, 0x70C1, 0x01,
                          (1 << Command402::CW_Operation_mode_specific0)>
    InterpolatedPositionMode3;

class Motor402 : public MotorBase
{
public:
  Motor402(std::shared_ptr<LelyDriverBridge> driver, ros2_canopen::State402::InternalState switching_state,
           std::string joint_name, ValueConversion position_conversion, ValueConversion velocity_conversion,
           uint16_t default_operation_mode, uint8_t channel,
           uint32_t state_switch_timeout_ms = 1000,
           bool homing_enabled = false, double homing_fast_speed = 0.0, double homing_slow_speed = 0.0,
           double homing_backoff_speed = 0.0, double homing_backoff_time = 0.5,
           double home_offset = 0.0,
           uint16_t home_switch_index = 0, uint8_t home_switch_subindex = 0,
           int32_t home_switch_active_value = 1, double home_max_travel = 6.283185307179586,
           double homing_timeout = 30.0)
    : MotorBase()
    , joint_name_(joint_name)
    , position_conversion_(std::move(position_conversion))
    , velocity_conversion_(std::move(velocity_conversion))
    , default_operation_mode_(default_operation_mode)
    , channel_(channel)
    , homing_enabled_(homing_enabled)
    , homing_fast_speed_(homing_fast_speed)
    , homing_slow_speed_(homing_slow_speed)
    , homing_backoff_speed_(homing_backoff_speed)
    , homing_backoff_time_(homing_backoff_time)
    , home_offset_(home_offset)
    , home_switch_index_(home_switch_index)
    , home_switch_subindex_(home_switch_subindex)
    , home_switch_active_value_(home_switch_active_value)
    , home_max_travel_(home_max_travel)
    , homing_timeout_(homing_timeout)
    , switching_state_(switching_state)
    , monitor_mode_(true)
    , state_switch_timeout_(state_switch_timeout_ms)
    , initialized_(false)
    , has_communication_failure_(false)
  {
    this->driver = driver;
    // Set feedback indices immediately so position/velocity can be read even before motor init
    // ponytail: hardcoded CIA402 offsets per channel, matches handleInit
    if (channel == 1)
    {
      position_feedback_index = 0x6064;
      speed_feedback_index = 0x606C;
    }
    else if (channel == 2)
    {
      position_feedback_index = 0x6864;
      speed_feedback_index = 0x686C;
    }
    else if (channel == 3)
    {
      position_feedback_index = 0x7064;
      speed_feedback_index = 0x706C;
    }
  }

  virtual bool setTarget(double val);
  virtual bool enterModeAndWait(uint16_t mode);
  virtual bool isModeSupported(uint16_t mode);
  virtual uint16_t getMode();
  bool readState();

  const std::string& getJointName() const
  {
    return joint_name_;
  }

  uint16_t getDefaultOperationMode() const
  {
    return default_operation_mode_;
  }

  /**
   * @brief Homing configuration, read from bus.yaml per motor channel.
   *
   * Homing itself is NOT implemented here: the motor never changes operation mode for it, it's
   * driven at configured speeds (via the normal setTarget()/PDO pathway, whatever mode is
   * already active) until isHomeSwitchTriggered() reports the configured digital object reads
   * home_switch_active_value_, by the homing state machine in canopen_ros2_control's Cia402System
   * (which owns write()). Homing procedure: backoff, fast approach, backoff, slow approach.
   * These getters just expose the bus.yaml config. home_max_travel_ is an independent safety bound.
   */
  bool isHomingEnabled() const
  {
    return homing_enabled_;
  }

  double getHomingFastSpeed() const
  {
    return homing_fast_speed_;
  }

  double getHomingSlowSpeed() const
  {
    return homing_slow_speed_;
  }

  double getHomingBackoffSpeed() const
  {
    return homing_backoff_speed_;
  }

  double getHomingBackoffTime() const
  {
    return homing_backoff_time_;
  }

  double getHomeOffset() const
  {
    return home_offset_;
  }

  uint16_t getHomeSwitchIndex() const
  {
    return home_switch_index_;
  }

  uint8_t getHomeSwitchSubindex() const
  {
    return home_switch_subindex_;
  }

  int32_t getHomeSwitchActiveValue() const
  {
    return home_switch_active_value_;
  }

  /**
   * @brief Independent safety bound (rad, magnitude) on total homing travel.
   *
   * Exists because the switch-detection read can fail/hang for reasons unrelated to whether
   * the switch is actually reached (see isHomeSwitchTriggered()'s comment - this is exactly
   * what was missing when a boolean-typed home switch object's read hung forever and drove a
   * motor into its end-stop). Homing must never rely solely on the switch read succeeding.
   */
  double getHomeMaxTravel() const
  {
    return home_max_travel_;
  }

  /**
   * @brief Overall time bound (seconds) for one homing run - the other independent safety
   * bound alongside getHomeMaxTravel(), in case the switch is never reached within a sane time
   * even without exceeding the travel limit (e.g. homing speeds configured too low).
   */
  double getHomingTimeout() const
  {
    return homing_timeout_;
  }

  void setDriver(std::shared_ptr<LelyDriverBridge> driver)
  {
    this->driver = driver;
  }

  /**
   * @brief Updates the device diagnostic information
   *
   * This function updates the diagnostic information of the device by updating the diagnostic
   * status message
   * @ref diagnostic_status_ and publishing it.
   */
  void handleDiag();
  /**
   * @brief Initialise the drive
   *
   * This function initialises the drive. This means, it first
   * attempts to bring the device to operational state (CIA402)
   * and then executes the chosen homing method.
   *
   */
  bool handleInit();
  /**
   * @brief Read objects of the drive
   *
   * This function should be called regularly. It reads the status word
   * from the device and translates it into the devices state.
   *
   */
  void handleRead();
  /**
   * @brief Writes objects to the drive
   *
   * This function should be called regularly. It writes the new command
   * word to the drive
   *
   */
  void handleWrite();
  /**
   * @brief Shutdowns the drive
   *
   * This function shuts down the drive by bringing it into
   * SwitchOn disabled state.
   *
   */
  bool handleShutdown();
  /**
   * @brief Executes a quickstop
   *
   * The function executes a quickstop.
   *
   */
  bool handleHalt();

  /**
   * @brief Recovers the device from fault
   *
   * This function tries to reset faults and
   * put the device back to operational state.
   *
   */
  bool handleRecover();

  /**
   * @brief Checks if there is a Fault
   *
   */
  bool isFaulty();

  /**
   * @brief Checks if there has been a communication failure recently.
   *
   * Will return true if communication failed, and false if everything is ok
   *
   */
  bool hasCommunicationFailure();

  /**
   * @brief Returns whether the motor is initialized
   *
   */
  bool isInitialized();

  /// Short reason for the most recent failure, empty if there has not been one.
  std::string getLastError();

  /// Records a failure reason and mirrors it to the debug log.
  void setLastError(const std::string& reason);

  /**
   * @brief Returns if the motor is initialized
   *
   */
  bool isHalted();

  /**
   * @brief Reports what the hardware interface's RPDO watchdog sees for this motor
   *
   * The CiA402 state machine cannot see this condition on its own: a drive that discards
   * its setpoints (for example because the RPDO carrying 0x60FF has its COB-ID invalid bit
   * set) still reports "Operation enabled" and "drive follows command value", because the
   * command it actually holds really is zero.
   *
   * @param status short human readable state, always surfaced as a diagnostics key
   * @param error whether to also raise the device summary to ERROR. Reserve this for a
   *              confirmed, unrecoverable fault: consumers treat any non-OK motor status as
   *              "system not ok" and will drop the robot out of manual mode, so a mere
   *              suspicion must leave this false.
   */
  void setMotionStatus(const std::string& status, bool error)
  {
    std::lock_guard<std::mutex> lock(motion_status_mutex_);
    motion_status_ = status;
    motion_error_ = error;
  }

  /**
   * @brief Register a new operation mode for the drive
   *
   * This function will register an operation mode for the drive.
   * It will check if the mode is supported by the drive by reading
   * 0x6508 object.
   *
   * @tparam T
   * @tparam Args
   * @param mode
   * @param args
   * @return true
   * @return false
   */
  template <typename T, typename... Args>
  bool registerModesChannel1(uint16_t mode, Args&&... args)
  {
    return mode_allocators1_
        .insert(std::make_pair(mode,
                               [args..., mode, this]() {
                                 if (isModeSupportedByDevice(mode, 1))
                                   registerMode(mode, ModeSharedPtr(new T(args...)), 1);
                               }))
        .second;
  }
  template <typename T, typename... Args>
  bool registerModesChannel2(uint16_t mode, Args&&... args)
  {
    return mode_allocators2_
        .insert(std::make_pair(mode,
                               [args..., mode, this]() {
                                 if (isModeSupportedByDevice(mode, 2))
                                   registerMode(mode, ModeSharedPtr(new T(args...)), 2);
                               }))
        .second;
  }
  template <typename T, typename... Args>
  bool registerModesChannel3(uint16_t mode, Args&&... args)
  {
    return mode_allocators3_
        .insert(std::make_pair(mode,
                               [args..., mode, this]() {
                                 if (isModeSupportedByDevice(mode, 3))
                                   registerMode(mode, ModeSharedPtr(new T(args...)), 3);
                               }))
        .second;
  }

  /**
   * @brief Tries to register the standard operation modes defined in cia402
   *
   */
  virtual void registerDefaultModes()
  {
    registerModesChannel1<ProfiledPositionMode>(MotorBase::Profiled_Position, driver);
    registerModesChannel1<VelocityMode1>(MotorBase::Velocity, driver);
    registerModesChannel1<ProfiledVelocityMode1>(MotorBase::Profiled_Velocity, driver);
    registerModesChannel1<ProfiledTorqueMode1>(MotorBase::Profiled_Torque, driver);
    registerModesChannel1<DefaultHomingMode>(MotorBase::Homing, driver);
    registerModesChannel1<InterpolatedPositionMode1>(MotorBase::Interpolated_Position, driver);
    registerModesChannel1<CyclicSynchronousPositionMode1>(MotorBase::Cyclic_Synchronous_Position, driver);
    registerModesChannel1<CyclicSynchronousVelocityMode1>(MotorBase::Cyclic_Synchronous_Velocity, driver);
    registerModesChannel1<CyclicSynchronousTorqueMode1>(MotorBase::Cyclic_Synchronous_Torque, driver);

    // !TODO Profiled Position Mode and homing Mode not supportet yet for Channel 2 and 3
    registerModesChannel2<VelocityMode2>(MotorBase::Velocity, driver);
    registerModesChannel2<ProfiledVelocityMode2>(MotorBase::Profiled_Velocity, driver);
    registerModesChannel2<ProfiledTorqueMode2>(MotorBase::Profiled_Torque, driver);
    registerModesChannel2<InterpolatedPositionMode2>(MotorBase::Interpolated_Position, driver);
    registerModesChannel2<CyclicSynchronousPositionMode2>(MotorBase::Cyclic_Synchronous_Position, driver);
    registerModesChannel2<CyclicSynchronousVelocityMode2>(MotorBase::Cyclic_Synchronous_Velocity, driver);
    registerModesChannel2<CyclicSynchronousTorqueMode2>(MotorBase::Cyclic_Synchronous_Torque, driver);

    registerModesChannel3<VelocityMode3>(MotorBase::Velocity, driver);
    registerModesChannel3<ProfiledVelocityMode3>(MotorBase::Profiled_Velocity, driver);
    registerModesChannel3<ProfiledTorqueMode3>(MotorBase::Profiled_Torque, driver);
    registerModesChannel3<InterpolatedPositionMode3>(MotorBase::Interpolated_Position, driver);
    registerModesChannel3<CyclicSynchronousPositionMode3>(MotorBase::Cyclic_Synchronous_Position, driver);
    registerModesChannel3<CyclicSynchronousVelocityMode3>(MotorBase::Cyclic_Synchronous_Velocity, driver);
    registerModesChannel3<CyclicSynchronousTorqueMode3>(MotorBase::Cyclic_Synchronous_Torque, driver);
  }

  double get_speed()
  {
    if (speed_feedback_index != 0 && this->driver != nullptr)
    {
      try
      {
        double value =
            velocity_conversion_.from_dev(this->driver->universal_get_value<int32_t>(speed_feedback_index, 0));
        has_communication_failure_ = false;
        return value;
      }
      catch (std::runtime_error& e)
      {
        // communication was unsuccessful
        has_communication_failure_ = true;
      }
    }
    return 0.0;
  }

  double get_position()
  {
    if (position_feedback_index != 0 && this->driver != nullptr)
    {
      try
      {
        double value =
            position_conversion_.from_dev(this->driver->universal_get_value<int32_t>(position_feedback_index, 0));
        has_communication_failure_ = false;
        return value;
      }
      catch (std::runtime_error& e)
      {
        // communication was unsuccessful
        has_communication_failure_ = true;
      }
    }
    return 0.0;
  }

  void set_diagnostic_status_msgs(std::shared_ptr<DiagnosticsCollector> status, bool enable)
  {
    this->enable_diagnostics_.store(enable);
    this->diag_collector_ = status;
  }

  /**
   * @brief Reads the configured home switch object and reports whether it's triggered.
   *
   * Uses universal_get_value<uint8_t>() - the same bounded-timeout (20ms) mechanism
   * get_position()/get_speed() already use successfully - rather than the generic
   * driver->sdo_read(COData) path, which dynamically dispatches on the object's CANopen
   * data type and has no case for BOOLEAN (0x0001). Roboteq's own digital-input status
   * object (0x2145) is BOOLEAN, not UNSIGNED8 like most other objects on this device, so
   * that path's promise is never fulfilled for it and the caller's wait() never returns -
   * found the hard way: homing hung forever and drove a motor into its end-stop.
   *
   * @param[out] triggered set to true if the object currently reads home_switch_active_value_
   * @return true if the read itself succeeded (triggered is meaningful), false on
   *         communication failure/timeout (caller should NOT treat that as "not triggered
   *         forever" without its own independent bound - see home_max_travel_)
   */
  bool isHomeSwitchTriggered(bool& triggered)
  {
    if (this->driver == nullptr)
    {
      return false;
    }
    try
    {
      uint8_t value = this->driver->universal_get_value<uint8_t>(home_switch_index_, home_switch_subindex_);
      triggered = (static_cast<int32_t>(value) == home_switch_active_value_);
      return true;
    }
    catch (std::exception&)
    {
      return false;
    }
  }

private:
  virtual bool isModeSupportedByDevice(uint16_t mode, uint8_t channel);
  void registerMode(uint16_t id, const ModeSharedPtr& m, uint8_t channel);

  ModeSharedPtr allocMode(uint16_t mode);

  bool switchMode(uint16_t mode);

  /// Sends a Fault Reset edge if the drive is disabled, not in Fault, and reports a warning.
  void pulseFaultResetOnWarning();

  bool switchState(const State402::InternalState& target);

  std::string joint_name_;

  ValueConversion position_conversion_;
  ValueConversion velocity_conversion_;

  // default operation mode to set
  uint16_t default_operation_mode_;

  // channel
  uint8_t channel_ = 1;

  // homing configuration (see the getters above for what these mean)
  bool homing_enabled_ = false;
  double homing_fast_speed_ = 0.0;
  double homing_slow_speed_ = 0.0;
  double homing_backoff_speed_ = 0.0;
  double homing_backoff_time_ = 0.5;  // seconds
  double home_offset_ = 0.0;
  uint16_t home_switch_index_ = 0;
  uint8_t home_switch_subindex_ = 0;
  int32_t home_switch_active_value_ = 1;
  double home_max_travel_ = 6.283185307179586;  // 2*pi rad, magnitude - see getHomeMaxTravel()
  double homing_timeout_ = 30.0;  // seconds - see getHomingTimeout()

  std::atomic<uint16_t> status_word_;
  uint16_t control_word_;
  std::mutex cw_mutex_;
  std::atomic<bool> start_fault_reset_;
  std::atomic<State402::InternalState> target_state_;

  State402 state_handler_;

  std::mutex map_mutex_;
  std::unordered_map<uint16_t, ModeSharedPtr> modes1_, modes2_, modes3_;
  typedef std::function<void()> AllocFuncType;
  std::unordered_map<uint16_t, AllocFuncType> mode_allocators1_, mode_allocators2_, mode_allocators3_;

  ModeSharedPtr selected_mode_;
  uint16_t mode_id_;
  std::condition_variable mode_cond_;
  std::mutex mode_mutex_;
  const State402::InternalState switching_state_;
  const bool monitor_mode_;
  // Upper bound for one CiA402 state transition. Pure dead time on every attempt that cannot
  // succeed (e-stop engaged, drive unpowered), so it is configurable.
  const std::chrono::milliseconds state_switch_timeout_;

  // Reason for the most recent failure, so a recurring problem stays diagnosable from the
  // default log without turning on debug output for the whole driver.
  std::mutex last_error_mutex_;
  std::string last_error_;

  //  !need to patch, that second channel is supported
  std::shared_ptr<LelyDriverBridge> driver;
  uint16_t status_word_entry_index = 0;
  uint16_t control_word_entry_index = 0;
  uint16_t op_mode_display_index = 0;
  uint16_t op_mode_index = 0;
  uint16_t supported_drive_modes_index = 0;
  uint16_t speed_feedback_index = 0;
  uint16_t position_feedback_index = 0;

  // whill switch to true when initialization procedure has finished
  bool initialized_ = false;
  bool has_communication_failure_ = false;

  // Set by the hardware interface's RPDO watchdog, read by handleDiag()
  std::string motion_status_;
  bool motion_error_ = false;
  std::mutex motion_status_mutex_;

  // Diagnostic components
  std::atomic<bool> enable_diagnostics_;
  std::shared_ptr<DiagnosticsCollector> diag_collector_;
};

}  // namespace ros2_canopen

#endif
