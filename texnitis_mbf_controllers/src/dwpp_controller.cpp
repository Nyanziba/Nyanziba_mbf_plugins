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

// DwppController mbf adapter implementation.

#include "texnitis_mbf_controllers/dwpp_controller.hpp"

#include <pluginlib/class_list_macros.hpp>

#include <texnitis_mbf_common/error_codes.hpp>
#include <texnitis_mbf_common/pose_conversions.hpp>
#include <texnitis_mbf_common/ros_logger_bridge.hpp>

namespace texnitis::mbf_controllers {

namespace ec  = ::texnitis::mbf_common::error_codes;
namespace mbc = ::texnitis::mbf_common;
namespace nc  = ::texnitis::nav_core;

namespace {

template <typename T>
T declareOrGet (const rclcpp::Node::SharedPtr &node, const std::string &full_name, const T &default_value) {
    if (!node->has_parameter (full_name)) {
        node->declare_parameter<T> (full_name, default_value);
    }
    return node->get_parameter (full_name).get_value<T> ();
}

}  // namespace

void DwppController::initialize (const std::string              name,
                                 const std::shared_ptr<::TF>   &tf,
                                 const rclcpp::Node::SharedPtr &node_handle) {
    name_       = name;
    node_       = node_handle;
    tf_         = tf;
    base_frame_ = declareOrGet<std::string> (node_handle, name + ".base_frame", std::string ("base_link"));

    nc::DwppParams params;
    const auto param = [&] (const char *key, double &field) {
        field = declareOrGet<double> (node_handle, name + "." + key, field);
    };
    param ("max_linear_velocity", params.max_linear_velocity);
    param ("max_angular_velocity", params.max_angular_velocity);
    param ("max_linear_acceleration", params.max_linear_acceleration);
    param ("max_linear_deceleration", params.max_linear_deceleration);
    param ("max_angular_acceleration", params.max_angular_acceleration);
    param ("max_angular_deceleration", params.max_angular_deceleration);
    param ("lookahead_time", params.lookahead_time);
    param ("min_lookahead_distance", params.min_lookahead_distance);
    param ("max_lookahead_distance", params.max_lookahead_distance);
    param ("min_turning_radius", params.min_turning_radius);
    param ("approach_distance", params.approach_distance);
    param ("approach_min_velocity", params.approach_min_velocity);
    param ("min_regulated_velocity", params.min_regulated_velocity);
    param ("yaw_alignment_gain", params.yaw_alignment_gain);
    param ("control_dt", params.control_dt);
    param ("goal_xy_tolerance", params.goal_checker.xy_tolerance);
    param ("goal_yaw_tolerance", params.goal_checker.yaw_tolerance);
    params.goal_checker.stateful = declareOrGet<bool> (node_handle, name + ".goal_stateful", params.goal_checker.stateful);

    core_ = std::make_unique<nc::DwppController> (params);
    core_->setLogger (mbc::makeRosLoggerBridge (node_handle->get_logger ().get_child (name)));

    RCLCPP_INFO (node_handle->get_logger (), "DwppController '%s' initialized", name_.c_str ());
}

uint32_t DwppController::computeVelocityCommands (const geometry_msgs::msg::PoseStamped  &pose,
                                                  const geometry_msgs::msg::TwistStamped &velocity,
                                                  geometry_msgs::msg::TwistStamped       &cmd_vel,
                                                  std::string                            &message) {
    (void) velocity;  // core は直前の指令値を現在速度として dynamic window を張る（Nav2 と同じ）
    cmd_vel                 = geometry_msgs::msg::TwistStamped ();
    cmd_vel.header.stamp    = pose.header.stamp;
    cmd_vel.header.frame_id = base_frame_;
    message.clear ();

    if (!core_) {
        message = "DwppController: not initialized";
        return ec::kCtrlNotInitialized;
    }
    if (cancel_requested_.load (std::memory_order_relaxed)) {
        message = "DwppController: cancelled";
        return ec::kCtrlCancelled;
    }

    nc::Twist2D out;
    const auto  status      = core_->computeCommand (mbc::toPose2D (pose), out);
    cmd_vel.twist.linear.x  = out.vx;
    cmd_vel.twist.linear.y  = out.vy;
    cmd_vel.twist.angular.z = out.wz;
    if (status != nc::ControllerResult::Success && status != nc::ControllerResult::GoalReached) {
        message = std::string ("DwppController: ") + nc::toString (status);
    }
    return ec::toMbfControllerOutcome (status);
}

bool DwppController::isGoalReached (double dist_tolerance, double angle_tolerance) {
    return core_ && core_->isGoalReached (dist_tolerance, angle_tolerance);
}

bool DwppController::setPlan (const std::vector<geometry_msgs::msg::PoseStamped> &plan) {
    if (!core_) {
        return false;
    }
    cancel_requested_.store (false, std::memory_order_relaxed);
    core_->setPlan (mbc::toPath2D (plan));
    return true;
}

bool DwppController::cancel () {
    cancel_requested_.store (true, std::memory_order_relaxed);
    if (core_) {
        core_->cancel ();
    }
    return true;
}

}  // namespace texnitis::mbf_controllers

PLUGINLIB_EXPORT_CLASS (texnitis::mbf_controllers::DwppController, mbf_simple_core::SimpleController)
