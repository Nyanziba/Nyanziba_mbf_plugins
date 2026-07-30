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


#include "texnitis_mbf_controllers/casadi_mppi_controller.hpp"

#include <pluginlib/class_list_macros.hpp>

#include <texnitis_mbf_common/error_codes.hpp>
#include <texnitis_mbf_common/pose_conversions.hpp>

namespace texnitis::mbf_controllers {

namespace ec = ::texnitis::mbf_common::error_codes;
namespace mbc = ::texnitis::mbf_common;
namespace nc = ::texnitis::nav_core;
namespace nm = ::texnitis::nav_core::mppi;

namespace {
template <typename T>
T declareOrGet(const rclcpp::Node::SharedPtr &node,
               const std::string &name,
               const T &default_value) {
    if (!node->has_parameter(name)) {
        node->declare_parameter<T>(name, default_value);
    }
    return node->get_parameter(name).get_value<T>();
}
}  // namespace

void CasadiMppiController::initialize(const std::string name,
                                      const std::shared_ptr<::TF> &tf,
                                      const rclcpp::Node::SharedPtr &node) {
    name_ = name;
    tf_ = tf;
    base_frame_ = declareOrGet<std::string>(node, name + ".base_frame", "base_link");
    nm::CasadiMppiParams params;
    params.horizon = static_cast<int>(
        declareOrGet<int64_t>(node, name + ".horizon", params.horizon));
    params.num_samples = static_cast<int>(
        declareOrGet<int64_t>(node, name + ".num_samples", params.num_samples));
    params.lambda = declareOrGet<double>(node, name + ".lambda", params.lambda);
    params.dt = declareOrGet<double>(node, name + ".dt", params.dt);
    params.v_max = declareOrGet<double>(node, name + ".v_max", params.v_max);
    params.omega_max =
        declareOrGet<double>(node, name + ".omega_max", params.omega_max);
    params.wheel_base =
        declareOrGet<double>(node, name + ".wheel_base", params.wheel_base);
    params.target_velocity =
        declareOrGet<double>(node, name + ".target_velocity", params.target_velocity);
    params.goal_xy_tolerance =
        declareOrGet<double>(node, name + ".goal_xy_tolerance",
                             params.goal_xy_tolerance);
    params.goal_yaw_tolerance =
        declareOrGet<double>(node, name + ".goal_yaw_tolerance",
                             params.goal_yaw_tolerance);
    params.occupied_threshold = static_cast<int>(
        declareOrGet<int64_t>(node, name + ".occupied_threshold",
                              params.occupied_threshold));
    params.unknown_is_obstacle =
        declareOrGet<bool>(node, name + ".unknown_is_obstacle",
                           params.unknown_is_obstacle);
    params.seed = static_cast<uint64_t>(
        declareOrGet<int64_t>(node, name + ".seed", params.seed));
    const auto sigma = declareOrGet<std::vector<double>>(
        node, name + ".sigma",
        {params.sigma(0), params.sigma(1), params.sigma(2)});
    const auto u_max = declareOrGet<std::vector<double>>(
        node, name + ".u_max",
        {params.u_max(0), params.u_max(1), params.u_max(2)});
    if (sigma.size() == 3) {
        params.sigma << sigma[0], sigma[1], sigma[2];
    }
    if (u_max.size() == 3) {
        params.u_max << u_max[0], u_max[1], u_max[2];
    }

    core_ = std::make_unique<nm::CasadiMppiController>(params);
    const auto map_topic =
        declareOrGet<std::string>(node, name + ".map_topic", "/map");
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    map_subscription_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        map_topic, qos,
        [this](const nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) {
            std::scoped_lock lock(core_mutex_);
            if (core_) {
                core_->setObstacleMap(mbc::toGridMapView(*message));
            }
        });
    RCLCPP_INFO(node->get_logger(),
                "CasadiMppiController '%s' initialized from 2026-R2-Packages "
                "(horizon=%d samples=%d map=%s)",
                name_.c_str(), params.horizon, params.num_samples, map_topic.c_str());
}

uint32_t CasadiMppiController::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped &pose,
    const geometry_msgs::msg::TwistStamped &velocity,
    geometry_msgs::msg::TwistStamped &cmd_vel,
    std::string &message) {
    cmd_vel = geometry_msgs::msg::TwistStamped();
    cmd_vel.header.stamp = pose.header.stamp;
    cmd_vel.header.frame_id = base_frame_;
    if (cancelled_.load(std::memory_order_relaxed)) {
        message = "CasadiMppiController: cancelled";
        return ec::kCtrlCancelled;
    }
    std::scoped_lock lock(core_mutex_);
    if (!core_) {
        message = "CasadiMppiController: not initialized";
        return ec::kCtrlNotInitialized;
    }
    const nc::Twist2D measured{
        velocity.twist.linear.x,
        velocity.twist.linear.y,
        velocity.twist.angular.z,
    };
    nc::Twist2D output;
    const auto result = core_->computeCommand(mbc::toPose2D(pose), measured, output);
    cmd_vel.twist.linear.x = output.vx;
    cmd_vel.twist.linear.y = output.vy;
    cmd_vel.twist.angular.z = output.wz;
    if (result != nc::ControllerResult::Success &&
        result != nc::ControllerResult::GoalReached) {
        message = std::string("CasadiMppiController: ") + nc::toString(result);
    } else {
        message.clear();
    }
    return ec::toMbfControllerOutcome(result);
}

bool CasadiMppiController::isGoalReached(double, double) {
    std::scoped_lock lock(core_mutex_);
    return core_ && core_->isGoalReached();
}

bool CasadiMppiController::setPlan(
    const std::vector<geometry_msgs::msg::PoseStamped> &plan) {
    std::scoped_lock lock(core_mutex_);
    if (!core_ || plan.empty()) {
        return false;
    }
    cancelled_.store(false, std::memory_order_relaxed);
    core_->setPlan(mbc::toPath2D(plan));
    return true;
}

bool CasadiMppiController::cancel() {
    cancelled_.store(true, std::memory_order_relaxed);
    std::scoped_lock lock(core_mutex_);
    if (core_) {
        core_->cancel();
    }
    return true;
}

}  // namespace texnitis::mbf_controllers

PLUGINLIB_EXPORT_CLASS(texnitis::mbf_controllers::CasadiMppiController,
                       mbf_simple_core::SimpleController)
