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


#pragma once

#include <rclcpp/rclcpp.hpp>
#include <texnitis_mbf_common/map_provider.hpp>
#include <texnitis_mbf_common/terrain_map_provider.hpp>
#include <texnitis_nav_core/planners/kinematic_time_astar_planner.hpp>

#include <nav_msgs/msg/path.hpp>
#include <texnitis_navigation_interfaces/msg/trajectory2_d.hpp>

#include <mbf_simple_core/simple_planner.h>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace texnitis::mbf_planners {

class KinematicTimeAStarPlanner final : public mbf_simple_core::SimplePlanner {
   public:
    void     initialize (const std::string name, const rclcpp::Node::SharedPtr &node) override;
    uint32_t makePlan (const geometry_msgs::msg::PoseStamped &start, const geometry_msgs::msg::PoseStamped &goal, double tolerance, std::vector<geometry_msgs::msg::PoseStamped> &plan, double &cost, std::string &message) override;
    bool     cancel () override;

   private:
    /// ノードのパラメータから探索パラメータと運動モデルを読み直し、コアを作り直す。
    /// KinematicTimeAStarPlanner はプラン間に持ち越す内部状態を持たないため、
    /// makePlan() の外側で作り直しても計画品質に影響しない。
    void rebuildCore (const rclcpp::Node::SharedPtr &node);

    /// core_ のスナップショットを取得する (ロックは取得中のみ保持)。
    [[nodiscard]] std::shared_ptr<::texnitis::nav_core::KinematicTimeAStarPlanner> currentCore () const;

    /// `ros2 param set` / `set_parameters` サービスからの要求を検証する
    /// (この時点ではまだノードへ値は反映されていない)。
    rcl_interfaces::msg::SetParametersResult validateParameters (const std::vector<rclcpp::Parameter> &parameters) const;

    std::string                                                      name_;
    std::string                                                      map_topic_{"/map"};
    std::string                                                      terrain_topic_{"/terrain_grid"};
    std::string                                                      global_frame_{"map"};
    rclcpp::Node::WeakPtr                                            node_;
    /// core_ ポインタの差し替え / 読み出しだけを保護する。計画実行中は保持
    /// しない (cancel() が別スレッドから割り込めなくなるため)。実行中の計画は
    /// shared_ptr のコピーが所有権を握るので、差し替えられても安全に完走する。
    mutable std::mutex                                               core_mutex_;
    std::shared_ptr<::texnitis::nav_core::KinematicTimeAStarPlanner> core_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr   parameter_callback_handle_;
    rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr post_parameter_callback_handle_;
    std::shared_ptr<::texnitis::mbf_common::MapProvider>             map_provider_;
    std::shared_ptr<::texnitis::mbf_common::TerrainMapProvider>      terrain_provider_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr                plan_pub_;
    rclcpp::Publisher<texnitis_navigation_interfaces::msg::Trajectory2D>::SharedPtr trajectory_pub_;
};

}  // namespace texnitis::mbf_planners
