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

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "urg_node/urg_node_parameters.hpp"

class UrgNodeParametersTest : public ::testing::Test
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

TEST_F(UrgNodeParametersTest, DefaultsAndReadOnly)
{
  auto node = std::make_shared<rclcpp::Node>("urg_parameter_defaults");
  urg_node_parameters::ParamListener listener(node);
  const auto params = listener.get_params();
  EXPECT_EQ(params.ip_address, "");
  EXPECT_EQ(params.ip_port, 10940);
  EXPECT_EQ(params.serial_port, "/dev/ttyACM0");
  EXPECT_TRUE(params.publish_intensity);
  EXPECT_EQ(params.cluster, 1);
  EXPECT_EQ(params.skip, 0);

  const std::vector<std::string> names = {
    "ip_address", "ip_port", "serial_port", "serial_baud", "calibrate_time",
    "synchronize_time", "publish_intensity", "publish_multiecho", "error_limit",
    "diagnostics_tolerance", "diagnostics_window_time", "get_detailed_status",
    "frame_id", "time_offset", "range_offset", "angle_min", "angle_max", "cluster", "skip"
  };
  for (const auto & name : names) {
    EXPECT_TRUE(node->describe_parameter(name).read_only) << name;
    EXPECT_FALSE(node->set_parameter(node->get_parameter(name)).successful) << name;
  }
}

TEST_F(UrgNodeParametersTest, ValidOverridesAtBounds)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("ip_port", 65535),
    rclcpp::Parameter("cluster", 99),
    rclcpp::Parameter("skip", 9),
    rclcpp::Parameter("diagnostics_window_time", 1.0)
  });
  auto node = std::make_shared<rclcpp::Node>("urg_parameter_bounds", options);
  urg_node_parameters::ParamListener listener(node);
  const auto params = listener.get_params();
  EXPECT_EQ(params.ip_port, 65535);
  EXPECT_EQ(params.cluster, 99);
  EXPECT_EQ(params.skip, 9);
  EXPECT_DOUBLE_EQ(params.diagnostics_window_time, 1.0);
}

TEST_F(UrgNodeParametersTest, RejectsInvalidOverrides)
{
  const std::vector<rclcpp::Parameter> invalid_parameters = {
    rclcpp::Parameter("ip_port", 0),
    rclcpp::Parameter("serial_baud", int64_t{2147483648}),
    rclcpp::Parameter("cluster", 100),
    rclcpp::Parameter("skip", -1),
    rclcpp::Parameter("skip", 10),
    rclcpp::Parameter("diagnostics_window_time", 0.5),
    rclcpp::Parameter("skip", "wrong type")
  };
  for (const auto & parameter : invalid_parameters) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({parameter});
    auto node = std::make_shared<rclcpp::Node>("urg_invalid_parameter", options);
    EXPECT_ANY_THROW(urg_node_parameters::ParamListener listener(node)) << parameter.get_name();
  }
}
