// Copyright (C) 2024 Cihat Kurtuluş Altıparmak
// Copyright (C) 2024 Prof. Dr. Tufan Kumbasar, ITU AI2S Lab
// Copyright (C) 2024 Prof. Dr. Behçet Uğur Töreyin
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#include "nav2_frenet_ilqr_controller/costs/longtitutal_velocity_cost.hpp"

namespace nav2_frenet_ilqr_controller
{
namespace costs
{

LongtitutalVelocityCost::LongtitutalVelocityCost()
: RclcppNodeCost()
{
}

void LongtitutalVelocityCost::initialize(
  const std::string & cost_plugin_name,
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  RclcppNodeCost::initialize(cost_plugin_name, parent, costmap_ros);

  auto node = parent.lock();
  declare_parameter_if_not_declared(
    node, cost_plugin_name_ + ".K_longtitutal_velocity", rclcpp::ParameterValue(5.0));

  declare_parameter_if_not_declared(
    node, cost_plugin_name_ + ".desired_velocity", rclcpp::ParameterValue(0.5));

  declare_parameter_if_not_declared(
    node, cost_plugin_name_ + ".distance_to_approach", rclcpp::ParameterValue(0.8));

  declare_parameter_if_not_declared(
    node, cost_plugin_name_ + ".desired_velocity_to_approach", rclcpp::ParameterValue(0.1));

  node->get_parameter(
    cost_plugin_name_ + ".K_longtitutal_velocity",
    K_longtitutal_velocity_);

  node->get_parameter(
    cost_plugin_name_ + ".desired_velocity",
    desired_velocity_);

  node->get_parameter(
    cost_plugin_name_ + ".distance_to_approach",
    distance_to_approach_);

  node->get_parameter(
    cost_plugin_name_ + ".desired_velocity_to_approach",
    desired_velocity_to_approach_);
}

double LongtitutalVelocityCost::cost(
  const FrenetTrajectory & frenet_trajectory,
  const CartesianTrajectory & /*cartesian_trajectory*/)
{
  double trajectory_cost = 0;

  double vel_optimum = desired_velocity_;
  if (!frenet_trajectory.empty()) {
    auto fstate_last = frenet_trajectory.back();
    if (info_.arclength - fstate_last[0] < distance_to_approach_) {
      vel_optimum = desired_velocity_to_approach_;
    } else {
      vel_optimum = desired_velocity_;
    }
  }

  for (size_t i = 0; i < frenet_trajectory.size(); ++i) {
    const auto & fstate = frenet_trajectory[i];
    trajectory_cost += (fstate[1] - vel_optimum) * (fstate[1] - vel_optimum);
    
    if (i >= 1) {
      double jerk = (frenet_trajectory[i][2] - frenet_trajectory[i - 1][2]) / 0.05;
      if (jerk < 0.5) {
        jerk = 0.0;
      }
      trajectory_cost += 0.01 * jerk * jerk;
    }
  }

  return K_longtitutal_velocity_ * trajectory_cost;
}

}  // namespace costs
}  // namespace nav2_frenet_ilqr_controller

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
  nav2_frenet_ilqr_controller::costs::LongtitutalVelocityCost,
  nav2_frenet_ilqr_controller::costs::RclcppNodeCost)
