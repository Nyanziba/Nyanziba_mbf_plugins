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


#include "texnitis_mbf_planners/kinematic_time_astar_planner.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <texnitis_mbf_common/error_codes.hpp>
#include <texnitis_mbf_common/pose_conversions.hpp>
#include <texnitis_mbf_common/ros_logger_bridge.hpp>
#include <texnitis_nav_core/motion_models/differential_drive_motion_model.hpp>
#include <texnitis_nav_core/motion_models/holonomic_motion_model.hpp>

#include <algorithm>
#include <cmath>

namespace texnitis::mbf_planners {
namespace nc  = ::texnitis::nav_core;
namespace mbc = ::texnitis::mbf_common;
namespace ec  = ::texnitis::mbf_common::error_codes;
namespace {
template <typename T>
T param (const rclcpp::Node::SharedPtr &node, const std::string &name, const T &fallback) {
    if (!node->has_parameter (name)) node->declare_parameter<T> (name, fallback);
    return node->get_parameter (name).get_value<T> ();
}
nc::MissingTerrainPolicy missingPolicy (const std::string &value) {
    if (value == "require_elevation") return nc::MissingTerrainPolicy::RequireElevation;
    if (value == "require_slope") return nc::MissingTerrainPolicy::RequireSlope;
    if (value == "require_all") return nc::MissingTerrainPolicy::RequireAll;
    return nc::MissingTerrainPolicy::Allow2DOnly;
}
}  // namespace

void KinematicTimeAStarPlanner::initialize (const std::string name, const rclcpp::Node::SharedPtr &node) {
    name_                        = name;
    node_                        = node;
    map_topic_                   = param<std::string> (node, name + ".map_topic", "/map");
    terrain_topic_               = param<std::string> (node, name + ".terrain_topic", "/terrain_grid");
    global_frame_                = param<std::string> (node, name + ".global_frame", "map");
    rebuildCore (node);
    map_provider_     = mbc::MapProvider::get (node);
    terrain_provider_ = mbc::TerrainMapProvider::get (node);
    map_provider_->subscribe (map_topic_);
    terrain_provider_->subscribe (terrain_topic_);
    plan_pub_ = node->create_publisher<nav_msgs::msg::Path> (name + "/plan", rclcpp::QoS (1).reliable ().transient_local ());
    trajectory_pub_ = node->create_publisher<texnitis_navigation_interfaces::msg::Trajectory2D> (name + "/trajectory", rclcpp::QoS (1).reliable ().transient_local ());

    // on_set は「まだ反映されていない要求値」を検証するフェーズ。
    parameter_callback_handle_ = node->add_on_set_parameters_callback (
        [this] (const std::vector<rclcpp::Parameter> &parameters) { return validateParameters (parameters); });
    // post_set は値がノードへ反映された後に呼ばれるので、ここで読み直して
    // コアを作り直す。二段構えにすることで「読み直し」ロジックを一本化できる。
    post_parameter_callback_handle_ = node->add_post_set_parameters_callback (
        [this, weak_node = rclcpp::Node::WeakPtr (node)] (const std::vector<rclcpp::Parameter> &parameters) {
            const std::string prefix = name_ + ".";
            const bool touches_this_plugin = std::any_of (parameters.begin (), parameters.end (), [&prefix] (const rclcpp::Parameter &parameter) {
                return parameter.get_name ().rfind (prefix, 0) == 0;
            });
            if (!touches_this_plugin) return;
            const auto locked_node = weak_node.lock ();
            if (!locked_node) return;
            rebuildCore (locked_node);
            RCLCPP_INFO (locked_node->get_logger (), "KinematicTimeAStarPlanner '%s': planner parameters reloaded.", name_.c_str ());
        });
}

void KinematicTimeAStarPlanner::rebuildCore (const rclcpp::Node::SharedPtr &node) {
    const std::string name       = name_;
    const std::string model_name = param<std::string> (node, name + ".motion_model", "holonomic");

    nc::KinematicTimeAStarParams p;
    p.heading_bins                            = static_cast<int> (param<int64_t> (node, name + ".heading_bins", p.heading_bins));
    p.max_iterations                          = static_cast<int> (param<int64_t> (node, name + ".max_iterations", p.max_iterations));
    p.planning_timeout                        = param<double> (node, name + ".planning_timeout", p.planning_timeout);
    p.heuristic_weight                        = param<double> (node, name + ".heuristic_weight", p.heuristic_weight);
    p.goal_yaw_tolerance                      = param<double> (node, name + ".goal_yaw_tolerance", p.goal_yaw_tolerance);
    p.map_preprocessor.occupied_threshold     = static_cast<int> (param<int64_t> (node, name + ".occupied_threshold", p.map_preprocessor.occupied_threshold));
    p.map_preprocessor.unknown_is_obstacle    = param<bool> (node, name + ".unknown_is_obstacle", p.map_preprocessor.unknown_is_obstacle);
    p.map_preprocessor.inflation_radius       = param<double> (node, name + ".inflation_radius", p.map_preprocessor.inflation_radius);
    p.map_preprocessor.max_step_height        = param<double> (node, name + ".max_step_height", p.map_preprocessor.max_step_height);
    p.map_preprocessor.max_slope              = param<double> (node, name + ".max_slope", p.map_preprocessor.max_slope);
    p.map_preprocessor.slope_cost_scale       = param<double> (node, name + ".slope_cost_scale", p.map_preprocessor.slope_cost_scale);
    p.map_preprocessor.missing_terrain_policy = missingPolicy (param<std::string> (node, name + ".missing_terrain_policy", "allow_2d_only"));
    p.terrain_vehicle.uphill_speed_scale_per_grade = param<double> (node, name + ".uphill_speed_scale_per_grade", p.terrain_vehicle.uphill_speed_scale_per_grade);
    p.terrain_vehicle.downhill_speed_scale_per_grade = param<double> (node, name + ".downhill_speed_scale_per_grade", p.terrain_vehicle.downhill_speed_scale_per_grade);
    p.terrain_vehicle.minimum_speed_scale = param<double> (node, name + ".minimum_terrain_speed_scale", p.terrain_vehicle.minimum_speed_scale);
    p.terrain_vehicle.maximum_longitudinal_grade = param<double> (node, name + ".maximum_longitudinal_grade", p.terrain_vehicle.maximum_longitudinal_grade);
    p.terrain_vehicle.track_width = param<double> (node, name + ".track_width", p.terrain_vehicle.track_width);
    p.terrain_vehicle.center_of_gravity_height = param<double> (node, name + ".center_of_gravity_height", p.terrain_vehicle.center_of_gravity_height);
    p.terrain_vehicle.rollover_safety_factor = param<double> (node, name + ".rollover_safety_factor", p.terrain_vehicle.rollover_safety_factor);
    p.terrain_vehicle.require_valid_slope = param<bool> (node, name + ".require_valid_slope", p.terrain_vehicle.require_valid_slope);

    std::shared_ptr<const nc::MotionModel> model;
    if (model_name == "differential_drive") {
        nc::DifferentialDriveMotionModelParams m;
        m.heading_bins             = p.heading_bins;
        m.primitive_length         = param<double> (node, name + ".primitive_length", m.primitive_length);
        m.max_linear_velocity      = param<double> (node, name + ".max_linear_velocity", m.max_linear_velocity);
        m.max_linear_acceleration  = param<double> (node, name + ".max_linear_acceleration", m.max_linear_acceleration);
        m.max_angular_velocity     = param<double> (node, name + ".max_angular_velocity", m.max_angular_velocity);
        m.max_angular_acceleration = param<double> (node, name + ".max_angular_acceleration", m.max_angular_acceleration);
        m.minimum_turning_radius   = param<double> (node, name + ".minimum_turning_radius", m.minimum_turning_radius);
        m.allow_in_place_rotation  = param<bool> (node, name + ".allow_in_place_rotation", m.allow_in_place_rotation);
        m.allow_reverse            = param<bool> (node, name + ".allow_reverse", m.allow_reverse);
        model                      = std::make_shared<nc::DifferentialDriveMotionModel> (m);
    } else {
        nc::HolonomicMotionModelParams m;
        m.heading_bins             = p.heading_bins;
        m.primitive_length         = param<double> (node, name + ".primitive_length", m.primitive_length);
        m.max_velocity_x           = param<double> (node, name + ".max_velocity_x", m.max_velocity_x);
        m.max_velocity_y           = param<double> (node, name + ".max_velocity_y", m.max_velocity_y);
        m.max_acceleration_x       = param<double> (node, name + ".max_acceleration_x", m.max_acceleration_x);
        m.max_acceleration_y       = param<double> (node, name + ".max_acceleration_y", m.max_acceleration_y);
        m.max_angular_velocity     = param<double> (node, name + ".max_angular_velocity", m.max_angular_velocity);
        m.max_angular_acceleration = param<double> (node, name + ".max_angular_acceleration", m.max_angular_acceleration);
        model                      = std::make_shared<nc::HolonomicMotionModel> (m);
    }
    auto core = std::make_shared<nc::KinematicTimeAStarPlanner> (p, model);
    core->setLogger (mbc::makeRosLoggerBridge (node->get_logger ().get_child (name)));

    std::scoped_lock lock (core_mutex_);
    core_ = std::move (core);
}

std::shared_ptr<nc::KinematicTimeAStarPlanner> KinematicTimeAStarPlanner::currentCore () const {
    std::scoped_lock lock (core_mutex_);
    return core_;
}

rcl_interfaces::msg::SetParametersResult KinematicTimeAStarPlanner::validateParameters (const std::vector<rclcpp::Parameter> &parameters) const {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    const std::string prefix = name_ + ".";
    const auto        reject = [&result] (const std::string &reason) {
        result.successful = false;
        result.reason     = reason;
    };

    for (const auto &parameter : parameters) {
        const std::string &full_name = parameter.get_name ();
        if (full_name.rfind (prefix, 0) != 0) continue;  // 他プラグインのパラメータ
        const std::string key = full_name.substr (prefix.size ());

        // 購読トピック・座標フレームは initialize() で一度だけ張った購読と
        // パブリッシャに紐づくため、動的変更しても実際の入出力は切り替わらない。
        if (key == "map_topic" || key == "terrain_topic" || key == "global_frame") {
            reject ("'" + full_name + "' is bound to subscriptions/publishers created at plugin initialization and cannot be switched at runtime. Restart the move_base_flex node instead.");
            return result;
        }
        // 運動モデルの切り替えは経路の可到達性の前提そのものを変えるため、
        // 走行中の差し替えは許可しない (誤設定で追従不能な経路が出るのを防ぐ)。
        if (key == "motion_model") {
            reject ("'" + full_name + "' changes the kinematic feasibility assumptions of every generated plan and must not be switched at runtime.");
            return result;
        }

        // 数値チューニング系は有限性と範囲だけ検証する。
        if (parameter.get_type () == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            const double value = parameter.as_double ();
            if (!std::isfinite (value)) {
                reject ("'" + full_name + "' must be a finite value.");
                return result;
            }
            static const std::vector<std::string> strictly_positive_keys{"planning_timeout", "primitive_length", "max_linear_velocity", "max_angular_velocity", "max_velocity_x", "max_velocity_y"};
            static const std::vector<std::string> non_negative_keys{"heuristic_weight", "goal_yaw_tolerance", "inflation_radius", "max_step_height", "max_slope", "slope_cost_scale", "minimum_terrain_speed_scale", "maximum_longitudinal_grade", "track_width", "center_of_gravity_height", "rollover_safety_factor", "max_linear_acceleration", "max_angular_acceleration", "max_acceleration_x", "max_acceleration_y", "minimum_turning_radius", "uphill_speed_scale_per_grade", "downhill_speed_scale_per_grade"};
            if (std::find (strictly_positive_keys.begin (), strictly_positive_keys.end (), key) != strictly_positive_keys.end () && value <= 0.0) {
                reject ("'" + full_name + "' must be > 0.");
                return result;
            }
            if (std::find (non_negative_keys.begin (), non_negative_keys.end (), key) != non_negative_keys.end () && value < 0.0) {
                reject ("'" + full_name + "' must be >= 0.");
                return result;
            }
        } else if (parameter.get_type () == rclcpp::ParameterType::PARAMETER_INTEGER) {
            const int64_t value = parameter.as_int ();
            if (key == "heading_bins" && value < 1) {
                reject ("'" + full_name + "' must be >= 1.");
                return result;
            }
            if (key == "max_iterations" && value < 0) {
                reject ("'" + full_name + "' must be >= 0 (0 means unlimited).");
                return result;
            }
            if (key == "occupied_threshold" && (value < 0 || value > 100)) {
                reject ("'" + full_name + "' must be within [0, 100].");
                return result;
            }
        }
    }
    return result;
}

uint32_t KinematicTimeAStarPlanner::makePlan (const geometry_msgs::msg::PoseStamped &start, const geometry_msgs::msg::PoseStamped &goal, double, std::vector<geometry_msgs::msg::PoseStamped> &plan, double &cost, std::string &message) {
    plan.clear ();
    cost = 0.0;
    message.clear ();
    // 計画の途中でコアが差し替わっても、このコピーが所有権を保持するので
    // 安全に完走できる (次回の makePlan から新しいパラメータが効く)。
    const auto core    = currentCore ();
    auto       map_msg = map_provider_ ? map_provider_->latest (map_topic_) : nullptr;
    if (!core || !map_msg) {
        message = "planner or map not initialized";
        return ec::kNotInitialized;
    }
    nc::TerrainLayersView layers;
    auto                  terrain_msg = terrain_provider_ ? terrain_provider_->latest (terrain_topic_) : nullptr;
    if (terrain_msg) {
        const size_t   total     = static_cast<size_t> (terrain_msg->info.width) * terrain_msg->info.height;
        const uint8_t *mask      = terrain_msg->valid_mask.size () == total ? terrain_msg->valid_mask.data () : nullptr;
        const auto     make_view = [&] (const auto &values, uint8_t required_bit) {
            nc::FloatGridView view;
            view.data                = values.data ();
            view.width               = static_cast<int> (terrain_msg->info.width);
            view.height              = static_cast<int> (terrain_msg->info.height);
            view.resolution          = terrain_msg->info.resolution;
            view.origin_x            = terrain_msg->info.origin.position.x;
            view.origin_y            = terrain_msg->info.origin.position.y;
            view.valid_mask          = mask;
            view.required_valid_bits = required_bit;
            return view;
        };
        if (terrain_msg->elevation_m.size () == total) layers.elevation = make_view (terrain_msg->elevation_m, 1U);
        if (terrain_msg->gradient_x.size () == total && terrain_msg->gradient_y.size () == total) layers.slope = nc::SlopeGridView{make_view (terrain_msg->gradient_x, 2U), make_view (terrain_msg->gradient_y, 2U)};
    }
    nc::Trajectory2D trajectory;
    const auto result = core->planTrajectoryWithTerrain (mbc::toGridMapView (*map_msg), layers, mbc::toPose2D (start), mbc::toPose2D (goal), trajectory);
    if (result != nc::PlanResult::Success) {
        message = std::string ("KinematicTimeAStarPlanner: ") + nc::toString (result);
        return ec::toMbfPlannerOutcome (result);
    }
    auto               node  = node_.lock ();
    const rclcpp::Time stamp = node ? node->now () : rclcpp::Time (0);
    nc::Path2D path;
    for (const auto &point : trajectory.points) path.poses.push_back (point.pose);
    plan = mbc::toPoseStampedVector (path, global_frame_, stamp);
    cost                     = core->lastPlanCost ();
    if (plan_pub_) {
        nav_msgs::msg::Path msg;
        msg.header.frame_id = global_frame_;
        msg.header.stamp    = stamp;
        msg.poses           = plan;
        plan_pub_->publish (msg);
    }
    if (trajectory_pub_) {
        texnitis_navigation_interfaces::msg::Trajectory2D msg;
        msg.header.frame_id = global_frame_;
        msg.header.stamp = stamp;
        msg.points.reserve (trajectory.points.size ());
        for (const auto &source : trajectory.points) {
            texnitis_navigation_interfaces::msg::TrajectoryPoint2D point;
            point.pose.position.x = source.pose.x;
            point.pose.position.y = source.pose.y;
            point.pose.orientation.z = std::sin (source.pose.yaw * 0.5);
            point.pose.orientation.w = std::cos (source.pose.yaw * 0.5);
            point.velocity.linear.x = source.velocity.vx;
            point.velocity.linear.y = source.velocity.vy;
            point.velocity.angular.z = source.velocity.wz;
            point.acceleration.linear.x = source.acceleration.vx;
            point.acceleration.linear.y = source.acceleration.vy;
            point.acceleration.angular.z = source.acceleration.wz;
            const auto nanoseconds = static_cast<int64_t> (std::llround (source.time_from_start * 1.0e9));
            point.time_from_start.sec = static_cast<int32_t> (nanoseconds / 1000000000LL);
            point.time_from_start.nanosec = static_cast<uint32_t> (nanoseconds % 1000000000LL);
            msg.points.push_back (point);
        }
        trajectory_pub_->publish (msg);
    }
    return ec::kSuccess;
}

bool KinematicTimeAStarPlanner::cancel () {
    // makePlan() 実行中でも割り込めるよう、ポインタ取得のみでロックを解放する。
    if (const auto core = currentCore ()) core->cancel ();
    return true;
}

}  // namespace texnitis::mbf_planners

PLUGINLIB_EXPORT_CLASS (texnitis::mbf_planners::KinematicTimeAStarPlanner, mbf_simple_core::SimplePlanner)
