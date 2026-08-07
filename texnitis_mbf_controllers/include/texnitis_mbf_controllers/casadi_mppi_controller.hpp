// Copyright 2026 Nyanziba
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.


/// @file
/// @brief MBF adapter for the R2 CasADi MPPI controller.

#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mbf_simple_core/simple_controller.h>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>

#include <texnitis_nav_core/mppi/casadi_mppi_controller.hpp>

namespace texnitis::mbf_controllers {

class CasadiMppiController final : public mbf_simple_core::SimpleController {
   public:
    void initialize(const std::string name,
                    const std::shared_ptr<::TF> &tf,
                    const rclcpp::Node::SharedPtr &node_handle) override;

    uint32_t computeVelocityCommands(const geometry_msgs::msg::PoseStamped &pose,
                                     const geometry_msgs::msg::TwistStamped &velocity,
                                     geometry_msgs::msg::TwistStamped &cmd_vel,
                                     std::string &message) override;
    bool isGoalReached(double dist_tolerance, double angle_tolerance) override;
    bool setPlan(const std::vector<geometry_msgs::msg::PoseStamped> &plan) override;
    bool cancel() override;

   private:
    /// `ros2 param set` / `set_parameters` サービスからの要求を検証する
    /// (この時点ではまだノードへ値は反映されていない)。
    rcl_interfaces::msg::SetParametersResult validateParameters(
        const std::vector<rclcpp::Parameter> &parameters) const;

    /// ノードのパラメータを読み直し、動的反映が安全なものだけをコアへ渡す。
    void applyTuningParameters(const rclcpp::Node::SharedPtr &node);

    std::string name_;
    std::string base_frame_{"base_link"};
    std::shared_ptr<::TF> tf_;
    std::unique_ptr<::texnitis::nav_core::mppi::CasadiMppiController> core_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
    /// core_ へのアクセス全般 (computeCommand / setPlan / パラメータ反映) を直列化する。
    mutable std::mutex core_mutex_;
    std::atomic<bool> cancelled_{false};
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
        parameter_callback_handle_;
    rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr
        post_parameter_callback_handle_;
};

}  // namespace texnitis::mbf_controllers
