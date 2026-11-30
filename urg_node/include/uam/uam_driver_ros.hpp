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

#ifndef UAM__UAM_DRIVER_ROS_HPP_
#define UAM__UAM_DRIVER_ROS_HPP_

#include <atomic>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <uam/uam_driver.hpp>
#include <uam/uam_driver_ros_params.hpp>
#include <uam/type_traits.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <locus_cpp/ros_util.hpp>

namespace uam
{
class UamROS : public rclcpp::Node
{
  /**
   * @brief Alias to validate if a given type has intensities field.
   */
  template <typename T>
  using detected_intensities = decltype(T::intensities);

  /**
   * @brief Pair of CRC and safety area as laser scan
   */
  using ScanWithCRC = std::pair<uint32_t, sensor_msgs::msg::LaserScan::ConstSharedPtr>;

  /**
   * @brief Safety Area Alias
   */
  using SafetyArea = std::map<uam::protocol::EYRAreaType, ScanWithCRC>;

  /**
   * @brief Laser Scan cached lookup, used to convert to cartesian coordiantes
   */
  struct LaserScanCachedLookup
  {
    float scan_angle_min { std::numeric_limits<float>::max() };
    float scan_angle_max { std::numeric_limits<float>::lowest() };
    float scan_angle_increment { std::numeric_limits<float>::lowest() };
    std::vector<float> sin_lookup;
    std::vector<float> cos_lookup;
  };

public:
  /**
   * @brief Constructor
   *
   * The class will immediately connect to the lidar and start publishing scans.
   *
   * @param[in] node_options - Node options, forwarded to rclcpp::Node
   */
  explicit UamROS(const rclcpp::NodeOptions & node_options = rclcpp::NodeOptions());

  /**
   * @brief Destructor
   *
   * Stops the timers and the lidar receiver thread before the members they use are destroyed
   */
  ~UamROS() override;

private:
  /**
   * @brief Get a snapshot of the scan parameters
   */
  std::shared_ptr<const ScanParameters> getScanParams() const
  {
    std::lock_guard<std::mutex> lock(scan_params_mutex_);
    return scan_params_;
  }

  /**
   * @brief Replace the scan parameters
   */
  void setScanParams(std::shared_ptr<const ScanParameters> scan_params)
  {
    std::lock_guard<std::mutex> lock(scan_params_mutex_);
    scan_params_ = std::move(scan_params);
  }

  /**
   * @brief Attempt to reconnect to the lidar if no scan are received
   */
  void scanWatchdogTimerCallback();

  /**
   * @brief Connect and configure
   *
   * @return true if successfully connected
   */
  bool configure();

  /**
   * @brief Attempt to connect to and configure the lidar in response to a timer event
   */
  void configureTimerCallback();

  /**
   * @brief Publish points in the configured reference safety area
   * @param ranges[in] - Pair of scan index and respective range, in meters
   * @param stamp[in] - Output message stamps
   */
  void publishPointsInArea(const std::vector<std::pair<size_t, float>>& ranges, const rclcpp::Time& stamp);

  /**
   * @brief Scan callback packet callback
   *
   * Dynamic reconfiguration (changing angle_min/angle_max/time_offset/range_offset/
   * discard_startup_data_s at runtime) is not implemented yet; these values are
   * read once at startup and applied in configure().
   *
   * @param[in] reply - Reply message
   * @param[in] wall_time - wall time
   */
  template <typename T>
  void scanCallback(const T& reply, const rclcpp::Time& wall_time)
  {
    bool discard_scan = false;
    {
      std::lock_guard<std::mutex> lock(watchdog_mutex_);
      scan_stamp_ = this->get_clock()->now();
      discard_scan = discard_data_until_.nanoseconds() != 0 && scan_stamp_ < discard_data_until_;
    }
    if (discard_scan)
    {
      // we already log about this somewhere else
      return;
    }
    const rclcpp::Duration time_offset = params_.time_offset;
    const double range_offset = params_.range_offset;

    // Update status
    updateStatus(reply.sensing_data);

    if (reply.sensing_data.lockout_state)
    {
      // According to the documentation, when the sensor gets into lockout state
      // it will keep sending pointcloud but the measurement values are not updated.
      LOCUS_LOG_WARN_STREAM_THROTTLE(logger_, 5.0, "Sensor is in lockout state, skipping scan readings!");
      return;
    }

    // Snapshot of the scan parameters; immutable, safe to read while a
    // concurrent reconfiguration replaces the member
    const std::shared_ptr<const ScanParameters> scan_params = getScanParams();
    if (!scan_params)
    {
      // The scan arrived before the first configuration completed
      return;
    }

    // Fill scan metadata and header
    sensor_msgs::msg::LaserScan msg;
    msg.header.frame_id = params_.frame_id;
    msg.angle_min = scan_params->getAngleMin();
    msg.angle_max = scan_params->getAngleMax();
    msg.angle_increment = scan_params->getAngleIncrement();
    msg.scan_time = scan_params->getScanPeriod();
    msg.time_increment = scan_params->getTimeIncrement();
    msg.range_min = scan_params->getRangeMin();
    msg.range_max = scan_params->getRangeMax();

    msg.header.stamp = wall_time + time_offset + rclcpp::Duration::from_seconds(scan_params->getAngularTimeOffset());

    // First and last steps (device step indices, always non-negative; held as
    // size_t for clean comparison against container sizes/indices below)
    const size_t first_step = scan_params->getFirstStep();
    const size_t last_step = scan_params->getLastStep();

    const auto number_of_readings = last_step - first_step + 1;

    if (reply.ranges.size() <= last_step)
    {
      LOCUS_LOG_ERROR_STREAM(
        logger_, "Unexpected outcome: " << reply.ranges.size() << " and last_step is " << last_step);
      return;
    }

    msg.ranges.reserve(number_of_readings);

    const sensor_msgs::msg::LaserScan::ConstSharedPtr safety_area =
      params_.reference_safety_area.has_value() &&
        safety_areas_.count(reply.sensing_data.area_number) &&
        0 != safety_areas_.at(reply.sensing_data.area_number).count(*params_.reference_safety_area) ?
        safety_areas_.at(reply.sensing_data.area_number).at(*params_.reference_safety_area).second :
        nullptr;

    std::vector<std::pair<size_t, float>> ranges_in_safety_area;
    bool any_finite_ranges = false;

    for (size_t idx = 0; idx < reply.ranges.size(); idx++)
    {
      // As we check each range, let us validate that if it is violating the area
      const auto within_fov = first_step <= idx && last_step >= idx;
      const auto& range = reply.ranges[idx];
      // Compute the range in meters
      auto range_m = (range != 0 && range < 0xFFFC) ?
                       static_cast<float>(range_offset) + static_cast<float>(range) / 1000.0f :
                       std::numeric_limits<float>::quiet_NaN();
      if (within_fov)
      {
        msg.ranges.push_back(range_m);
        if (!std::isnan(range_m))
        {
          any_finite_ranges = true;
        }
      }

      if (safety_area != nullptr && !std::isnan(range_m))
      {
        const auto& safety_range = safety_area->ranges[idx];
        if (!std::isnan(safety_range) && range_m <= safety_range)
        {
          ranges_in_safety_area.push_back(std::make_pair(idx, range_m));
        }
      }
    }

    if (!any_finite_ranges)
    {
      // This driver/lidar combination will periodically boot up and publish all nan ranges for a moment.
      // If this happens after a lidar power cycle (when the rest of the system is initialized), it breaks the
      // laser filtering pipeline. The likelihood of nominally receiving all nan readings in our use case is so
      // infinitesimally small we can just skip publishing in this case.
      LOCUS_LOG_WARN_STREAM_THROTTLE(logger_, 5.0, "All ranges are NaN/invalid, skipping scan publish!");
      // We return early to avoid publishing misleading scans or area information.
      return;
    }

    if constexpr (is_detected<detected_intensities, T>::value)
    {
      msg.intensities.reserve(number_of_readings);
      std::copy(
        reply.intensities.begin() + first_step,
        reply.intensities.begin() + last_step + 1,
        std::back_inserter(msg.intensities));
    }
    else
    {
      // else is required by the if constexpr
    }
    // Publish Scan
    scan_publisher_->publish(msg);

    // Publish Points in area
    // We still want to call this even if ranges_in_safety_area is empty,
    // This is mainly due to the fact that we might need to clean previous observations
    // from the consumer of this data.
    publishPointsInArea(ranges_in_safety_area, msg.header.stamp);
  }

  /**
   * @brief Request status service callback
   *
   * @param[in] request_header - request header (unused)
   * @param[in] req - request
   * @param[in] res - response
   */
  void statusCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std_srvs::srv::Trigger::Request::SharedPtr req,
    const std_srvs::srv::Trigger::Response::SharedPtr res);

  /**
   * @brief Trigger reconfigure routine
   */
  void triggerReconfigure();

  /**
   * @brief Lidar hard reset
   *
   * This issues a blocking call to the lidar_hard_reset_service_. It is only
   * safe to call this from a callback group other than the one driving the
   * executor's only thread; this node must be spun with a
   * rclcpp::executors::MultiThreadedExecutor for this call to complete
   * without deadlocking.
   *
   * @return true if successfully reset
   */
  bool lidarHardReset();

  /**
   * @brief Update status
   *
   * @param[in] sensing_data - Last received sensing data
   * @param[in] override_check - Boolean to override comparison between last status and sensing_data
   */
  void updateStatus(const protocol::sensing_data::SensingDataHeader& sensing_data, const bool override_check = false);

  /**
   * @brief Advertise safety area type publishers
   */
  void advertiseSafetyAreaPublishers();

  /**
   * @brief Publish Safety Area scans
   * @param[in] area_number - The lidar safety area number
   */
  void publishSafetyArea(const size_t area_number);

  /**
   * @brief Read Safety areas from lidar
   */
  void readSafetyAreas();

  /**
   * @brief Convert VR reply into single string
   * @return VR00 reply as string
   */
  static inline std::string toString(const protocol::VR00CommandReply& reply)
  {
    return std::string(
      "Firmware_version is: " +
      std::string(reply.version_details.firmware_version.data(), reply.version_details.firmware_version.size()) +
      std::string(
        "\nSensor_model is: " +
        std::string(reply.version_details.sensor_model.data(), reply.version_details.sensor_model.size())) +
      std::string(
        "\nSerial Number is: " +
        std::string(reply.version_details.serial_number.data(), reply.version_details.serial_number.size())));
  }

private:
  /**
   * \defgroup Lidar communication Section
   * @{
   */

  /**
   * @brief Flag indicating the lidar is configured
   */
  std::atomic_bool configured_;

  /**
   * @brief Counter of configure attempts
   */
  uint32_t configure_attempts_;

  /**
   * @brief Object to interface with the lidar
   */
  UamDriver lidar_;

  /**
   * @brief Lidar safety areas
   */
  std::map<size_t, SafetyArea> safety_areas_;

  /**@}*/

  /**
   * \defgroup Configuration details section
   * @{
   */

  /**
   * @brief UAM configuration parameters
   */
  std::shared_ptr<uam_driver_parameters::ParamListener> param_listener_;
  UamROSParams params_;

  /**@}*/

  /**
   * \defgroup Watchdog section
   * @{
   */

  /**
   * @brief Synchronization guard for watchdog variables accessed by ROS and lidar callbacks
   */
  std::mutex watchdog_mutex_;

  /**
   * @brief Watchdog timer to reconnect if no sectors are received
   */
  rclcpp::TimerBase::SharedPtr scan_watchdog_timer_;

  /**
   * @brief The last received scan sector timestamp
   */
  rclcpp::Time scan_stamp_;

  /**
   * @brief The last time the lidar was configured
   */
  rclcpp::Time configured_stamp_;

  /**
   * @brief Drop outgoing scan data until this ROS time
   */
  rclcpp::Time discard_data_until_;

  /**@}*/

  /**
   * \defgroup ROS members
   * @{
   */

  /**
   * @brief Configure Timer
   */
  rclcpp::TimerBase::SharedPtr configure_timer_;

  /**
   * @brief One-shot timer that performs the initial lidar configuration
   */
  rclcpp::TimerBase::SharedPtr init_timer_;

  /**
   * @brief Safety Area publishers
   */
  std::array<rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr, uam::protocol::EYRAreaType::MAX>
    safety_area_publishers_;

  /**
   * @brief Safety area violation points
   */
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_in_area_pub_;

  /**
   * @brief Safety area violation markers
   */
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr points_in_area_markers_pub_;

  /**
   * @brief Scan Parameters
   *
   * Written on (re)configuration, read concurrently by the receiver thread
   * and the status service; accessed only through getScanParams()/setScanParams()
   */
  std::shared_ptr<const ScanParameters> scan_params_;

  /**
   * @brief Guards scan_params_
   */
  mutable std::mutex scan_params_mutex_;

  /**
   * @brief Cached sin/cos lookup for points-in-area conversion; used only by the receiver thread
   */
  LaserScanCachedLookup points_in_area_lut_;

  /**
   * @brief Scan parameters the lookup table was built from; used only by the receiver thread
   */
  std::shared_ptr<const ScanParameters> points_in_area_lut_params_;

  /**
   * @brief Reused points-in-area cloud message; used only by the receiver thread
   */
  sensor_msgs::msg::PointCloud2 points_in_area_cloud_;

  /**
   * @brief Scan Publisher
   */
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_publisher_;

  /**
   * @brief Status Publisher
   *
   * Publishes lidar status on request
   */
  rclcpp::Publisher<urg_node_msgs::msg::Status>::SharedPtr status_on_request_publisher_;

  /**
   * @brief Status Publisher
   *
   * Publishes lidar status on update
   */
  rclcpp::Publisher<urg_node_msgs::msg::Status>::SharedPtr status_on_update_publisher_;

  /**
   * @brief Status Service
   */
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr request_status_service_;

  /**
   * @brief Lidar hard reset service client
   *
   * Used to cycle the lidar power
  */
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr lidar_hard_reset_client_;

  /**
   * @brief Mutually exclusive group that serializes the init/configure/watchdog timers
   */
  rclcpp::CallbackGroup::SharedPtr timer_callback_group_;

  /**
   * @brief Dedicated callback group for the (blocking) lidar hard reset service client,
   * so its response can be processed while a timer callback is blocked waiting for it.
   * Requires this node be spun with a MultiThreadedExecutor.
   */
  rclcpp::CallbackGroup::SharedPtr lidar_hard_reset_callback_group_;

  /**
   * @brief Last restart time
   *
   * Used to track the restart time of the lidar
   */
  std::optional<rclcpp::Time> last_restart_time_;

  /**
   * @brief Last received sensing data status
   */
  protocol::sensing_data::SensingDataHeader last_received_status_;

  /**
   * @brief Flag the receiver thread to publish the status no mater if it
   * is equal to the last published one
   */
  std::atomic_bool publish_status_requested_;

  /**@}*/

  /**
   * @brief Logger object used for debug info
   */
  locus_cpp::Logger logger_;
};
}  // namespace uam

#endif  // UAM__UAM_DRIVER_ROS_HPP_
