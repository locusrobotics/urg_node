/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2023, Locus Robotics
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

#ifndef UAM__UAM_DRIVER_ROS_PARAMS_HPP_
#define UAM__UAM_DRIVER_ROS_PARAMS_HPP_

#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <uam/protocol_types/uam_protocol_types.hpp>

namespace uam_driver_parameters
{
struct Params;
class ParamListener;
}

namespace uam
{
/**
 * @brief UAM driver ros parameters
 */
struct UamROSParams
{
public:
  /**
   * @brief Convert generated parameters to driver configuration.
   */
  static UamROSParams fromParams(
    const uam_driver_parameters::Params& params, const rclcpp::Logger& logger);

  /**
   * @brief Controls (filters) the angle of the first range measurement in radians.
   */
  double angle_min;

  /**
   * @brief Controls (filters) the angle of the last range measurement in radians
   */
  double angle_max;

  /**
   * @brief The frame id attached to the LaserScan message header
   */
  std::string frame_id;

  /**
   * @brief The IP Address of the lidar server
   */
  std::string ip_address;

  /**
   * @brief The tcp client port number the client/robot/NUC is using to communicate with laser
   */
  unsigned int ip_port;

  /**
   * @brief Flag to log safety area CRC
   */
  bool log_safety_areas_crc;

  /**
   * @brief If the update_laser_status service is to be provided
   */
  bool provide_laser_status_service;

  /**
   * @brief User range Offset
   */
  double range_offset;

  /**
   * @brief Period between lidar reconfiguration attempts
   */
  rclcpp::Duration reconfiguration_timeout;

  /**
   * @brief Update Laser Status service name
   */
  std::string request_status_service;

  /**
   * @brief If no scan sectors have been received after this many seconds, reconnect to the lidar
   */
  rclcpp::Duration scan_timeout;

  /**
   * @brief The topic name where LaserScan messages will be published
   */
  std::string scan_topic;

  /**
   * @brief The topic name where LaserScan messages will be published
   */
  std::string status_topic;

  /**
   * @brief The topic name where the area violating points will be published
   * as sensor_msgs::PointCloud2
   */
  std::string points_in_safety_area_topic;

  /**
   * @brief The service name to request the lidar to power cycle
   */
  std::string lidar_hard_reset_service;

  /**
    * @brief The minimum time between lidar power cycles
  */
  rclcpp::Duration lidar_power_cycle_interval;

  /**
   * @brief Number of configure attempts before attempting hard reset
   */
  int configure_attempts;

  /**
   * @brief Drop scan data for this long after each startup/reconnect, in seconds
   */
  double discard_startup_data_s;

  /**
   * @brief If points are detected within this area, these will be published
   * on the points_in_safety_area topic
   */
  std::optional<uam::protocol::EYRAreaType> reference_safety_area;

  /**
   * @brief Additional time offset to add to the lidar timestamps to compensate for unmeasured delays
   */
  rclcpp::Duration time_offset;

  /**
   * @brief Enable or disable intensity readings
   */
  bool use_intensity;

  /**
   * @brief Enable or disable high resolution (multi-echo).
   *
   * This setting cannot be set to true if intensity is to be used
   */
  bool use_multi_echo;

  /**
   * @brief Time to wait for a reply to a sent command
   */
  rclcpp::Duration command_reply_timeout;

  /**
   * @brief Time to wait for a command send to complete
   */
  rclcpp::Duration command_send_timeout;

  /**
   * @brief Time to wait for the lidar power-cycle service response
   */
  rclcpp::Duration lidar_hard_reset_timeout;

  /**
   * @brief Number of scan cycles the status service waits for a status update
   */
  int status_request_scan_cycles;
};
}  // namespace uam

#endif  // UAM__UAM_DRIVER_ROS_PARAMS_HPP_
