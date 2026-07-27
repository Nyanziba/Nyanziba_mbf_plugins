/// @file
/// @brief MBF adapter for the R2 CasADi MPPI controller.

#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>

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
    std::string name_;
    std::string base_frame_{"base_link"};
    std::shared_ptr<::TF> tf_;
    std::unique_ptr<::texnitis::nav_core::mppi::CasadiMppiController> core_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
    mutable std::mutex core_mutex_;
    std::atomic<bool> cancelled_{false};
};

}  // namespace texnitis::mbf_controllers
