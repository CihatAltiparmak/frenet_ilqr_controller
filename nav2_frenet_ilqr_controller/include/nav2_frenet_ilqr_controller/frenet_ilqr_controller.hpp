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

#ifndef NAV2_FRENET_ILQR_CONTROLLER__FRENET_ILQR_CONTROLLER_HPP_
#define NAV2_FRENET_ILQR_CONTROLLER__FRENET_ILQR_CONTROLLER_HPP_

#include <string>
#include <vector>
#include <memory>
#include <algorithm>
#include <mutex>

#include "nav2_core/controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "pluginlib/class_loader.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "std_msgs/msg/bool.hpp"
#include "nav2_frenet_ilqr_controller/path_handler.hpp"
#include "nav2_frenet_ilqr_controller/parameter_handler.hpp"
#include "nav2_frenet_ilqr_controller/trajectory_visualizer.hpp"
#include "nav2_frenet_ilqr_controller/policies/rclcpp_node_policy.hpp"
#include "nav2_frenet_ilqr_controller/costs/rclcpp_node_cost.hpp"
#include "nav2_frenet_ilqr_controller/trajectory_handlers/diff_drive_trajectory_handler.hpp"
#include "nav2_frenet_ilqr_controller/trajectory_handlers/omni_drive_trajectory_handler.hpp"
#include "frenet_trajectory_planner/type_definitions.hpp"
#include "frenet_trajectory_planner/frenet_trajectory_planner.hpp"
#include "ilqr_trajectory_tracker/ilqr_optimizer.hpp"

namespace nav2_frenet_ilqr_controller
{

/**
 * @class nav2_frenet_ilqr_controller::FrenetILQRController
 * @brief Regulated pure pursuit controller plugin
 */
class FrenetILQRController : public nav2_core::Controller
{
public:
  /**
   * @brief Constructor for nav2_frenet_ilqr_controller::FrenetILQRController
   */
  FrenetILQRController() = default;

  /**
   * @brief Destrructor for nav2_frenet_ilqr_controller::FrenetILQRController
   */
  ~FrenetILQRController() override = default;

  /**
   * @brief Configure controller state machine
   * @param parent WeakPtr to node
   * @param name Name of plugin
   * @param tf TF buffer
   * @param costmap_ros Costmap2DROS object of environment
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  /**
   * @brief Cleanup controller state machine
   */
  void cleanup() override;

  /**
   * @brief Activate controller state machine
   */
  void activate() override;

  /**
   * @brief Deactivate controller state machine
   */
  void deactivate() override;

  nav_msgs::msg::Path truncateGlobalPlanWithLookAheadDist(
    const geometry_msgs::msg::PoseStamped & pose_stamped,
    const nav_msgs::msg::Path & path,
    const double lookahead_distance);

  /**
   * @brief Compute the best command given the current pose and velocity, with possible debug information
   *
   * Same as above computeVelocityCommands, but with debug results.
   * If the results pointer is not null, additional information about the twists
   * evaluated will be in results after the call.
   *
   * @param pose      Current robot pose
   * @param velocity  Current robot velocity
   * @param goal_checker   Ptr to the goal checker for this task in case useful in computing commands
   * @return          Best command
   */
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * /*goal_checker*/) override;

<<<<<<< HEAD
  Vector3d findOptimalInputForTrajectory(
    const frenet_trajectory_planner::CartesianState & c_state_robot,
    const frenet_trajectory_planner::CartesianTrajectory & robot_cartesian_trajectory);

  bool cancel();
=======
  bool cancel() override;
>>>>>>> 3d7e100 (Change value cost function(cost-to-go function) presentation for user defined additional costs and add curvature cost for iLQR (#102))

  /**
   * @brief nav2_core setPlan - Sets the global plan
   * @param path The global plan
   */
  void setPlan(const nav_msgs::msg::Path & path) override;

  /**
   * @brief Limits the maximum linear speed of the robot.
   * @param speed_limit expressed in absolute value (in m/s)
   * or in percentage from maximum robot speed.
   * @param percentage Setting speed limit in percentage if true
   * or in absolute values in false case.
   */
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  void reset();

  void addPoliciesFromPlugins();
  void addCostsFromPlugins();

protected:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string plugin_name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_;
  rclcpp::Logger logger_ {rclcpp::get_logger("FrenetILQRController")};

  double control_duration_;

  std::unique_ptr<nav2_frenet_ilqr_controller::PathHandler> path_handler_;
  TrajectoryVisualizer trajectory_visualizer_;
  std::unique_ptr<nav2_frenet_ilqr_controller::ParameterHandler> parameter_handler_;
  frenet_trajectory_planner::FrenetTrajectoryPlanner frenet_trajectory_planner_;
  std::unique_ptr<trajectory_handlers::TrajectoryHandler> trajectory_handler_;
  Parameters * params_;
};

}  // namespace nav2_frenet_ilqr_controller

#endif  // NAV2_FRENET_ILQR_CONTROLLER__FRENET_ILQR_CONTROLLER_HPP_
