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

#include <uam/uam_driver_ros_params.hpp>
#include <urg_node/uam_driver_parameters.hpp>

#include <locus_cpp/ros_util.hpp>

namespace uam
{
UamROSParams UamROSParams::fromParams(
  const uam_driver_parameters::Params& generated, const rclcpp::Logger& ros_logger)
{
  if (generated.publish_multiecho && generated.publish_intensity)
  {
    const locus_cpp::Logger logger(ros_logger);
    LOCUS_LOG_WARN_STREAM(logger, "Multiecho and intensity are not supported. Publishing only intensity.");
  }
  const std::optional<protocol::EYRAreaType> reference_safety_area =
    generated.reference_safety_area_type == -1 ?
    std::nullopt :
    std::optional<protocol::EYRAreaType>(
      static_cast<protocol::EYRAreaType>(generated.reference_safety_area_type));

  return UamROSParams{
    generated.angle_min,
    generated.angle_max,
    generated.frame_id,
    generated.ip_address,
    static_cast<unsigned int>(generated.ip_port),
    generated.log_safety_areas_crc,
    generated.provide_laser_status_service,
    generated.range_offset,
    rclcpp::Duration::from_seconds(generated.reconfiguration_timeout),
    generated.request_status_service,
    rclcpp::Duration::from_seconds(generated.scan_timeout),
    generated.topic,
    generated.status_topic,
    generated.points_in_safety_area_topic,
    generated.lidar_hard_reset_service,
    rclcpp::Duration::from_seconds(generated.lidar_power_cycle_interval),
    static_cast<int>(generated.configure_attempts),
    generated.discard_startup_data_s,
    reference_safety_area,
    rclcpp::Duration::from_seconds(generated.time_offset),
    generated.publish_intensity,
    generated.publish_multiecho && !generated.publish_intensity,
    rclcpp::Duration::from_seconds(generated.command_reply_timeout),
    rclcpp::Duration::from_seconds(generated.command_send_timeout),
    rclcpp::Duration::from_seconds(generated.lidar_hard_reset_timeout),
    static_cast<int>(generated.status_request_scan_cycles)
  };
}

}  // namespace uam
