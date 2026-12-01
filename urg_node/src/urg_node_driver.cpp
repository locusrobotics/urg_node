/*
 * Copyright (c) 2013, Willow Garage, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * Author: Chad Rockey, Michael Carroll, Mike O'Driscoll
 */

#include "urg_node/urg_node_driver.hpp"
#include "urg_node/urg_node_parameters.hpp"

#include <atomic>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace urg_node
{

// Useful typedefs
typedef diagnostic_updater::FrequencyStatusParam FrequencyStatusParam;

UrgNode::UrgNode(const rclcpp::NodeOptions & node_options)
: Node("urg_node", node_options),
  diagnostic_updater_(this),
  error_count_(0),
  freq_min_(0.0),
  close_diagnostics_(true),
  close_scan_(true),
  publish_intensity_(false),
  publish_multiecho_(false),
  service_yield_(false),
  logger_(this->get_logger())
{
  initSetup();
}

void UrgNode::initSetup()
{
  device_status_.detailed_status.error_code = 0;
  device_status_.detailed_status.lockout_state = false;

  param_listener_ = std::make_shared<urg_node_parameters::ParamListener>(
    this->get_node_parameters_interface(), this->get_logger());
  const auto params = std::make_shared<const urg_node_parameters::Params>(param_listener_->get_params());
  params_ = params;
  param_listener_->setUserCallback([this](const urg_node_parameters::Params& updated_params) {
    std::atomic_store(
      &params_, std::make_shared<const urg_node_parameters::Params>(updated_params));
  });
  publish_intensity_ = params->publish_intensity;
  publish_multiecho_ = params->publish_multiecho;

  if (params->ip_address.empty() && params->serial_port.empty())
  {
    LOCUS_LOG_FATAL(logger_, "Either ip_address or serial_port must be configured.");
    throw std::runtime_error("either ip_address or serial_port must be configured");
  }
  if (params->ip_address.empty())
  {
    LOCUS_LOG_INFO_STREAM(logger_,
      "Using serial connection on " << params->serial_port << " at " << params->serial_baud << " baud");
  }
  else
  {
    LOCUS_LOG_INFO_STREAM(logger_,
      "Using Ethernet connection to " << params->ip_address << ":" << params->ip_port);
  }

  // Set up publishers and diagnostics updaters, we only need one
  if (publish_multiecho_)
  {
    echoes_pub_ = std::make_unique<laser_proc::LaserPublisher>(this->get_node_topics_interface(), 20);
  }
  else
  {
    laser_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", 20);
  }

  status_service_ = this->create_service<std_srvs::srv::Trigger>(
    "update_laser_status",
    std::bind(
      &UrgNode::statusCallback, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  status_pub_ = this->create_publisher<urg_node_msgs::msg::Status>(
    "laser_status", rclcpp::QoS(1).transient_local());

  diagnostic_updater_.add("Hardware Status", this, &UrgNode::populateDiagnosticsStatus);

  // Put this in a separate thread since connecting might take a while, and a
  // Node's constructor must return promptly (e.g. when loaded as a component).
  run_thread_ = std::thread(std::bind(&UrgNode::run, this));
}

UrgNode::~UrgNode()
{
  if (run_thread_.joinable())
  {
    run_thread_.join();
  }
  if (diagnostics_thread_.joinable())
  {
    // Clean up our diagnostics thread.
    close_diagnostics_ = true;
    diagnostics_thread_.join();
  }
  if (scan_thread_.joinable())
  {
    close_scan_ = true;
    scan_thread_.join();
  }
}

bool UrgNode::updateStatus()
{
  bool result = false;
  service_yield_ = true;
  std::unique_lock<std::mutex> lock(lidar_mutex_);

  if (urg_)
  {
    device_status_.status_str = urg_->getSensorStatus();
    if (std::atomic_load(&params_)->get_detailed_status)
    {
      if (urg_->getAR00Status(device_status_.detailed_status))
      {
        urg_node_msgs::msg::Status msg;
        msg.operating_mode = device_status_.detailed_status.operating_mode;
        msg.error_status = device_status_.detailed_status.error_state;
        msg.error_code = device_status_.detailed_status.error_code;
        msg.lockout_status = device_status_.detailed_status.lockout_state;
        msg.area_number = device_status_.detailed_status.area_number;
        msg.ossd1_state = device_status_.detailed_status.ossd1_state;
        msg.ossd2_state = device_status_.detailed_status.ossd2_state;
        msg.warning1_state = device_status_.detailed_status.warning1_state;
        msg.warning2_state = device_status_.detailed_status.warning2_state;
        msg.optical_window_contaminated = device_status_.detailed_status.optical_window_contaminated;
        // TODO(carlos-m159): Detection log should not be requested together with status.
        // For now keep the old code commented out.
        // UrgDetectionReport report;
        // if (urg_->getDL00Status(report))
        // {
        //   msg.area_number = report.area;
        //   msg.distance = report.distance;
        //   msg.angle = report.angle;
        // }
        // else
        // {
        //   LOCUS_LOG_WARN(logger_, "Failed to get detection report.");
        // }

        // Publish the status on the latched topic for inspection.
        status_pub_->publish(msg);
        result = true;
      }
      else
      {
        LOCUS_LOG_WARN(logger_, "Failed to retrieve status");
      }
    }
  }
  return result;
}

void UrgNode::statusCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std_srvs::srv::Trigger::Request::SharedPtr req,
  const std_srvs::srv::Trigger::Response::SharedPtr res)
{
  (void) request_header;
  (void) req;

  LOCUS_LOG_INFO(logger_, "Got update lidar status callback");
  res->success = false;
  res->message = "Laser not ready";

  if (updateStatus())
  {
    res->message = "Status retrieved";
    res->success = true;
  }
  else
  {
    res->message = "Failed to update status";
    res->success = false;
  }
}

void UrgNode::calibrate_time_offset()
{
  std::unique_lock<std::mutex> lock(lidar_mutex_);
  if (!urg_)
  {
    LOCUS_LOG_DEBUG_THROTTLE(logger_, 10, "Unable to calibrate time offset. Not Ready.");
    return;
  }
  try
  {
    // Don't let outside interruption effect lidar offset.
    LOCUS_LOG_INFO(logger_, "Starting calibration. This will take a few seconds.");
    LOCUS_LOG_WARN(logger_, "Time calibration is still experimental.");
    rclcpp::Duration latency = urg_->computeLatency(10);
    LOCUS_LOG_INFO(logger_, "Calibration finished. Latency is: %.4f.", latency.seconds());
  }
  catch (const std::runtime_error& e)
  {
    LOCUS_LOG_FATAL(logger_, "Could not calibrate time offset: %s", e.what());
    rclcpp::sleep_for(std::chrono::seconds(1));
    rclcpp::shutdown();
  }
}

// Diagnostics update task to be run in a thread.
void UrgNode::updateDiagnostics()
{
  const auto period =
    std::chrono::duration<double>(std::atomic_load(&params_)->diagnostics_update_period);
  while (!close_diagnostics_)
  {
    diagnostic_updater_.force_update();
    std::this_thread::sleep_for(period);
  }
}

// Populate a diagnostics status message.
void UrgNode::populateDiagnosticsStatus(diagnostic_updater::DiagnosticStatusWrapper& stat)
{
  if (!urg_)
  {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Not Connected");
    return;
  }

  if (!urg_->getIPAddress().empty())
  {
    stat.add("IP Address", urg_->getIPAddress());
    stat.add("IP Port", urg_->getIPPort());
  }
  else
  {
    stat.add("Serial Port", urg_->getSerialPort());
    stat.add("Serial Baud", urg_->getSerialBaud());
  }

  if (!urg_->isStarted())
  {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Not Connected: " + device_status_.status_str);
  }
  else if (!sensorStatusOk(device_status_.status_str))
  {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Abnormal status: " + device_status_.status_str);
  }
  else if (device_status_.detailed_status.error_code != 0)
  {
    stat.summaryf(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "Lidar reporting error code: %X",
      device_status_.detailed_status.error_code);
  }
  else if (device_status_.detailed_status.lockout_state)
  {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Lidar locked out.");
  }
  else
  {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Streaming");
  }

  stat.add("Vendor Name", device_status_.vendor_name);
  stat.add("Product Name", device_status_.product_name);
  stat.add("Firmware Version", device_status_.firmware_version);
  stat.add("Firmware Date", device_status_.firmware_date);
  stat.add("Protocol Version", device_status_.protocol_version);
  stat.add("Device ID", device_status_.device_id);
  stat.add("Computed Latency", urg_->getComputedLatency().seconds());
  stat.add("User Time Offset", user_time_offset_.load());

  // Things not explicitly required by REP-0138, but still interesting.
  stat.add("Device Status", device_status_.status_str);
  stat.add("Scan Retrieve Error Count", error_count_);

  stat.add("Lidar Error Code", device_status_.detailed_status.error_code);
  stat.add("Locked out", device_status_.detailed_status.lockout_state);
}

bool UrgNode::connect()
{
  // Don't let external access to retrieve
  // status during the connection process.
  std::unique_lock<std::mutex> lock(lidar_mutex_);
  const auto params = std::atomic_load(&params_);

  try
  {
    urg_.reset();  // Clear any previous connections();
    if (!params->ip_address.empty())
    {
      EthernetConnection connection{params->ip_address, static_cast<int>(params->ip_port)};
      urg_ = std::make_unique<urg_node::URGCWrapper>(
        connection, publish_intensity_, publish_multiecho_, params->synchronize_time, this->get_logger());
    }
    else
    {
      SerialConnection connection{params->serial_port, static_cast<int>(params->serial_baud)};
      urg_ = std::make_unique<urg_node::URGCWrapper>(
        connection, publish_intensity_, publish_multiecho_, params->synchronize_time, this->get_logger());
    }

    std::stringstream ss;
    ss << "Connected to";
    if (publish_multiecho_)
    {
      ss << " multiecho";
    }
    if (!params->ip_address.empty())
    {
      ss << " network";
    }
    else
    {
      ss << " serial";
    }
    ss << " device with";
    if (publish_intensity_)
    {
      ss << " intensity and";
    }
    ss << " ID: " << urg_->getDeviceID();
    LOCUS_LOG_INFO_STREAM(logger_, ss.str());

    device_status_.status_str = urg_->getSensorStatus();
    device_status_.vendor_name = urg_->getVendorName();
    device_status_.product_name = urg_->getProductName();
    device_status_.firmware_version = urg_->getFirmwareVersion();
    device_status_.firmware_date = urg_->getFirmwareDate();
    device_status_.protocol_version = urg_->getProtocolVersion();
    device_status_.device_id = urg_->getDeviceID();

    diagnostic_updater_.setHardwareID(urg_->getDeviceID());

    // The publish frequency changes based on the number of skipped scans.
    // Update accordingly here.
    freq_min_ = 1.0 / (urg_->getScanPeriod() * (params->skip + 1));

    // clamp angle min and max to device limits
    const double min_angle = urg_->getAngleMinLimit();
    const double max_angle = urg_->getAngleMaxLimit();
    double angle_min = params->angle_min < min_angle ? min_angle :
      (params->angle_min > max_angle ? max_angle : params->angle_min);
    double angle_max = params->angle_max < min_angle ? min_angle :
      (params->angle_max > max_angle ? max_angle : params->angle_max);
    if (!urg_->setAngleLimitsAndCluster(angle_min, angle_max, static_cast<int>(params->cluster)))
    {
      LOCUS_LOG_ERROR_THROTTLE(logger_, 10.0, "Failed to set angle limits and cluster");
      return false;
    }
    urg_->setAngleLimitsAndCluster(angle_min, angle_max, static_cast<int>(params->cluster));
    urg_->setSkip(static_cast<int>(params->skip));
    applyScanParameters(*std::atomic_load(&params_));

    return true;
  }
  catch (const std::runtime_error& e)
  {
    LOCUS_LOG_ERROR_THROTTLE(logger_, 10.0, "Error connecting to Hokuyo: %s", e.what());
    urg_.reset();
    return false;
  }
  catch (const std::exception& e)
  {
    LOCUS_LOG_ERROR_THROTTLE(logger_, 10.0, "Unknown error connecting to Hokuyo: %s", e.what());
    urg_.reset();
    return false;
  }

  return false;
}

void UrgNode::applyScanParameters(const urg_node_parameters::Params& params)
{
  urg_->setFrameId(params.frame_id);
  urg_->setUserLatency(params.time_offset);
  user_time_offset_.store(urg_->getUserTimeOffset().seconds());
  urg_->setRangeOffset(static_cast<float>(params.range_offset));
}

void UrgNode::scanThread()
{
  const bool calibrate_time = std::atomic_load(&params_)->calibrate_time;
  std::shared_ptr<const urg_node_parameters::Params> scan_params;
  while (!close_scan_)
  {
    if (!urg_)
    {
      if (!connect())
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        continue;  // Connect failed, sleep, try again.
      }
    }

    if (calibrate_time)
    {
      calibrate_time_offset();
    }

    if (!urg_ || !rclcpp::ok())
    {
      continue;
    }

    // Before starting, update the status
    updateStatus();

    // Start the urgwidget
    try
    {
      // If the connection failed, don't try and connect
      // pointer is invalid.
      if (!urg_)
      {
        continue;  // Return to top of main loop, not connected.
      }
      device_status_.status_str = urg_->getSensorStatus();
      urg_->start();
      LOCUS_LOG_INFO(logger_, "Streaming data.");
      // Clear the error count.
      error_count_ = 0;
    }
    catch (const std::runtime_error& e)
    {
      LOCUS_LOG_ERROR_THROTTLE(logger_, 10.0, "Error starting Hokuyo: %s", e.what());
      urg_.reset();
      rclcpp::sleep_for(std::chrono::seconds(1));
      continue;  // Return to top of main loop
    }
    catch (...)
    {
      LOCUS_LOG_ERROR_THROTTLE(logger_, 10.0, "Unknown error starting Hokuyo");
      urg_.reset();
      rclcpp::sleep_for(std::chrono::seconds(1));
      continue;  // Return to top of main loop
    }

    while (!close_scan_)
    {
      // Don't allow external access during grabbing the scan.
      try
      {
        std::unique_lock<std::mutex> lock(lidar_mutex_);
        auto current_params = std::atomic_load(&params_);
        if (scan_params != current_params)
        {
          applyScanParameters(*current_params);
          scan_params = std::move(current_params);
        }
        if (publish_multiecho_)
        {
          sensor_msgs::msg::MultiEchoLaserScan msg;
          if (urg_->grabScan(msg))
          {
            echoes_pub_->publish(msg);
            echoes_freq_->tick();
          }
          else
          {
            LOCUS_LOG_WARN_THROTTLE(logger_, 10.0, "Could not grab multi echo scan.");
            device_status_.status_str = urg_->getSensorStatus();
            error_count_++;
          }
        }
        else
        {
          sensor_msgs::msg::LaserScan msg;
          if (urg_->grabScan(msg))
          {
            laser_pub_->publish(msg);
            laser_freq_->tick();
          }
          else
          {
            LOCUS_LOG_WARN_THROTTLE(logger_, 10.0, "Could not grab single echo scan.");
            device_status_.status_str = urg_->getSensorStatus();
            error_count_++;
          }
        }
      }
      catch (...)
      {
        LOCUS_LOG_ERROR_THROTTLE(logger_, 10.0, "Unknown error grabbing Hokuyo scan.");
        error_count_++;
      }

      if (service_yield_)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        service_yield_ = false;
      }

      // Reestablish conneciton if things seem to have gone wrong.
      if (error_count_ > std::atomic_load(&params_)->error_limit)
      {
        LOCUS_LOG_ERROR_THROTTLE(logger_, 10.0, "Error count exceeded limit, reconnecting.");
        urg_.reset();
        rclcpp::sleep_for(std::chrono::seconds(2));

        break;  // Return to top of main loop
      }
    }
  }
}

bool UrgNode::sensorStatusOk(const std::string& status) const
{
  static std::string SENSOR_WORKS_WELL = std::string("Sensor works well.");
  static std::string SENSOR_STABLE_NO_ERROR = std::string("Stable 000 no error.");
  static std::string SENSOR_WORKING_NORMALLY = std::string("sensor is working normally");

  return (status == SENSOR_WORKS_WELL || status == SENSOR_STABLE_NO_ERROR || status == SENSOR_WORKING_NORMALLY);
}

void UrgNode::run()
{
  const auto params = std::atomic_load(&params_);
  // Setup initial connection
  connect();

  // Stop diagnostics
  if (!close_diagnostics_)
  {
    close_diagnostics_ = true;
    diagnostics_thread_.join();
  }

  if (publish_multiecho_)
  {
    echoes_freq_ = std::make_unique<diagnostic_updater::HeaderlessTopicDiagnostic>(
      "Laser Echoes",
      diagnostic_updater_,
      FrequencyStatusParam(
        &freq_min_, &freq_min_, params->diagnostics_tolerance, params->diagnostics_window_time));
  }
  else
  {
    laser_freq_ = std::make_unique<diagnostic_updater::HeaderlessTopicDiagnostic>(
      "Laser Scan",
      diagnostic_updater_,
      FrequencyStatusParam(
        &freq_min_, &freq_min_, params->diagnostics_tolerance, params->diagnostics_window_time));
  }

  // Now that we are setup, kick off diagnostics.
  close_diagnostics_ = false;
  diagnostics_thread_ = std::thread(std::bind(&UrgNode::updateDiagnostics, this));

  // Start scanning now that everything is configured.
  close_scan_ = false;
  scan_thread_ = std::thread(std::bind(&UrgNode::scanThread, this));
}
}  // namespace urg_node

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(urg_node::UrgNode)
