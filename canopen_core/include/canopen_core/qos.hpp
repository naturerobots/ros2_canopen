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

#ifndef CANOPEN_CORE__QOS_HPP_
#define CANOPEN_CORE__QOS_HPP_

#include <rclcpp/qos.hpp>
#include <rclcpp/version.h>
#include <rmw/qos_profiles.h>

namespace ros2_canopen
{
/**
 * @brief QoS for create_service() / create_client().
 *
 * rclcpp >= 17 (Iron+) has the rclcpp::QoS overloads. The rmw_qos_profile_t overloads are
 * deprecated in Jazzy and removed in Lyrical, but they are the only ones on Humble.
 * Both variants mean rmw_qos_profile_services_default.
 */
inline auto services_qos()
{
#if RCLCPP_VERSION_MAJOR >= 17
  return rclcpp::ServicesQoS();
#else
  return rmw_qos_profile_services_default;
#endif
}

/**
 * @brief Like services_qos(), but with history KEEP_ALL (used by the ros2_control controllers).
 */
inline auto services_qos_keep_all()
{
#if RCLCPP_VERSION_MAJOR >= 17
  return rclcpp::ServicesQoS().keep_all();
#else
  auto profile = rmw_qos_profile_services_default;
  profile.history = RMW_QOS_POLICY_HISTORY_KEEP_ALL;
  profile.depth = 1;
  return profile;
#endif
}
}  // namespace ros2_canopen

#endif  // CANOPEN_CORE__QOS_HPP_
