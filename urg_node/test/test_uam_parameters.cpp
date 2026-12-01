/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, Locus Robotics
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

#include <gtest/gtest.h>

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "uam/uam_driver_ros_params.hpp"
#include "urg_node/uam_driver_parameters.hpp"
#include "urg_node/uam_status_aggregator_parameters.hpp"

class UamParametersTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }
};

TEST_F(UamParametersTest, DriverDefaultsAndReadOnly)
{
  auto node = std::make_shared<rclcpp::Node>("uam_parameter_defaults");
  uam_driver_parameters::ParamListener listener(node);
  const auto params = uam::UamROSParams::fromParams(listener.get_params(), node->get_logger());
  EXPECT_DOUBLE_EQ(params.angle_min, -2.36);
  EXPECT_DOUBLE_EQ(params.angle_max, 2.36);
  EXPECT_EQ(params.ip_address, "localhost");
  EXPECT_EQ(params.ip_port, 10940u);
  EXPECT_DOUBLE_EQ(params.scan_timeout.seconds(), 5.0);
  EXPECT_FALSE(params.reference_safety_area.has_value());
  EXPECT_TRUE(params.use_intensity);
  EXPECT_FALSE(params.use_multi_echo);

  const std::vector<std::string> names = {
    "angle_min", "angle_max", "publish_intensity", "publish_multiecho", "frame_id",
    "ip_address", "ip_port", "reconfiguration_timeout", "scan_timeout",
    "topic", "status_topic", "points_in_safety_area_topic",
    "provide_laser_status_service", "request_status_service", "lidar_hard_reset_service",
    "log_safety_areas_crc", "reference_safety_area_type"
  };
  for (const auto & name : names) {
    EXPECT_TRUE(node->describe_parameter(name).read_only) << name;
    EXPECT_FALSE(node->set_parameter(node->get_parameter(name)).successful) << name;
  }
}

TEST_F(UamParametersTest, DriverDynamicParametersInvokeCallback)
{
  auto node = std::make_shared<rclcpp::Node>("uam_parameter_updates");
  uam_driver_parameters::ParamListener listener(node);
  auto updated = uam::UamROSParams::fromParams(listener.get_params(), node->get_logger());
  int callback_count = 0;
  listener.setUserCallback([&](const auto & params) {
    updated = uam::UamROSParams::fromParams(params, node->get_logger());
    ++callback_count;
  });

  const std::vector<std::string> names = {
    "time_offset", "range_offset", "configure_attempts",
    "lidar_power_cycle_interval", "discard_startup_data_s"
  };
  for (const auto & name : names) {
    EXPECT_FALSE(node->describe_parameter(name).read_only) << name;
  }

  const auto result = node->set_parameters_atomically({
    rclcpp::Parameter("time_offset", -0.5),
    rclcpp::Parameter("range_offset", 0.1),
    rclcpp::Parameter("configure_attempts", 2),
    rclcpp::Parameter("lidar_power_cycle_interval", 12.5),
    rclcpp::Parameter("discard_startup_data_s", 3.0)
  });
  ASSERT_TRUE(result.successful) << result.reason;
  EXPECT_EQ(callback_count, 1);
  EXPECT_DOUBLE_EQ(updated.time_offset.seconds(), -0.5);
  EXPECT_DOUBLE_EQ(updated.range_offset, 0.1);
  EXPECT_EQ(updated.configure_attempts, 2);
  EXPECT_DOUBLE_EQ(updated.lidar_power_cycle_interval.seconds(), 12.5);
  EXPECT_DOUBLE_EQ(updated.discard_startup_data_s, 3.0);
  EXPECT_EQ(updated.ip_address, "localhost");
  EXPECT_FALSE(updated.reference_safety_area.has_value());

  const auto rejected_batch = node->set_parameters_atomically({
    rclcpp::Parameter("time_offset", 1.0),
    rclcpp::Parameter("configure_attempts", -1)
  });
  EXPECT_FALSE(rejected_batch.successful);
  EXPECT_EQ(callback_count, 1);
  EXPECT_DOUBLE_EQ(updated.time_offset.seconds(), -0.5);

  const std::vector<rclcpp::Parameter> invalid_parameters = {
    rclcpp::Parameter("time_offset", std::numeric_limits<double>::quiet_NaN()),
    rclcpp::Parameter("time_offset", -5.01),
    rclcpp::Parameter("time_offset", 5.01),
    rclcpp::Parameter("range_offset", std::numeric_limits<double>::infinity()),
    rclcpp::Parameter("range_offset", -5.01),
    rclcpp::Parameter("range_offset", 5.01),
    rclcpp::Parameter("configure_attempts", -1),
    rclcpp::Parameter("lidar_power_cycle_interval", -1.0),
    rclcpp::Parameter("discard_startup_data_s", -1.0)
  };
  for (const auto & parameter : invalid_parameters) {
    EXPECT_FALSE(node->set_parameter(parameter).successful) << parameter.get_name();
    EXPECT_EQ(callback_count, 1);
  }

  for (const double bound : {-5.0, 5.0}) {
    const auto at_bound = node->set_parameters_atomically({
      rclcpp::Parameter("time_offset", bound),
      rclcpp::Parameter("range_offset", bound)
    });
    ASSERT_TRUE(at_bound.successful) << at_bound.reason;
    EXPECT_DOUBLE_EQ(updated.time_offset.seconds(), bound);
    EXPECT_DOUBLE_EQ(updated.range_offset, bound);
  }
}

TEST_F(UamParametersTest, DriverConvertsOverrides)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("ip_port", 65535),
    rclcpp::Parameter("reference_safety_area_type", 3),
    rclcpp::Parameter("time_offset", -0.5),
    rclcpp::Parameter("scan_timeout", 2.5),
    rclcpp::Parameter("topic", "test_scan"),
    rclcpp::Parameter("publish_intensity", true),
    rclcpp::Parameter("publish_multiecho", true)
  });
  auto node = std::make_shared<rclcpp::Node>("uam_parameter_overrides", options);
  uam_driver_parameters::ParamListener listener(node);
  const auto params = uam::UamROSParams::fromParams(listener.get_params(), node->get_logger());
  EXPECT_EQ(params.ip_port, 65535u);
  ASSERT_TRUE(params.reference_safety_area.has_value());
  EXPECT_EQ(*params.reference_safety_area, uam::protocol::EYRAreaType::warning_2);
  EXPECT_DOUBLE_EQ(params.time_offset.seconds(), -0.5);
  EXPECT_DOUBLE_EQ(params.scan_timeout.seconds(), 2.5);
  EXPECT_EQ(params.scan_topic, "test_scan");
  EXPECT_TRUE(params.use_intensity);
  EXPECT_FALSE(params.use_multi_echo);
}

TEST_F(UamParametersTest, DriverRejectsInvalidOverrides)
{
  const std::vector<rclcpp::Parameter> invalid_parameters = {
    rclcpp::Parameter("ip_port", 0),
    rclcpp::Parameter("ip_port", 65536),
    rclcpp::Parameter("reference_safety_area_type", -2),
    rclcpp::Parameter("reference_safety_area_type", 4),
    rclcpp::Parameter("configure_attempts", -1),
    rclcpp::Parameter("scan_timeout", -1.0),
    rclcpp::Parameter("scan_timeout", 1.0e12),
    rclcpp::Parameter("discard_startup_data_s", -1.0),
    rclcpp::Parameter("time_offset", std::numeric_limits<double>::quiet_NaN()),
    rclcpp::Parameter("ip_port", "wrong type")
  };
  for (const auto & parameter : invalid_parameters) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({parameter});
    auto node = std::make_shared<rclcpp::Node>("uam_invalid_parameter", options);
    EXPECT_ANY_THROW(uam_driver_parameters::ParamListener listener(node)) << parameter.get_name();
  }
}

TEST_F(UamParametersTest, AggregatorOverridesAndReadOnly)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("status_topics", std::vector<std::string>{"front/status", "rear/status"}),
    rclcpp::Parameter("publish_on_change", true)
  });
  auto node = std::make_shared<rclcpp::Node>("uam_aggregator_parameters", options);
  uam_status_aggregator_parameters::ParamListener listener(node);
  const auto params = listener.get_params();
  EXPECT_EQ(params.status_topics, (std::vector<std::string>{"front/status", "rear/status"}));
  EXPECT_TRUE(params.publish_on_change);
  for (const auto & name : {"status_topics", "publish_on_change"}) {
    EXPECT_TRUE(node->describe_parameter(name).read_only) << name;
    EXPECT_FALSE(node->set_parameter(node->get_parameter(name)).successful) << name;
  }
}

TEST_F(UamParametersTest, AggregatorRejectsInvalidType)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("status_topics", "not an array")});
  auto node = std::make_shared<rclcpp::Node>("uam_aggregator_invalid", options);
  EXPECT_ANY_THROW(uam_status_aggregator_parameters::ParamListener listener(node));
}
