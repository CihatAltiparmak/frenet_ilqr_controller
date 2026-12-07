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

#include <ilqr_trajectory_tracker/models/diff_robot_model.hpp>
#include <Eigen/Dense>
#include <cmath>

using namespace Eigen;  // NOLINT

namespace ilqr_trajectory_tracker
{

DiffDriveRobotModel::DiffDriveRobotModel(const double curvature_coeff)
: Model<4, 2>(), curvature_coeff_(curvature_coeff)
{
}

DiffDriveRobotModel::StateT DiffDriveRobotModel::applySystemDynamics(
  const StateT & x, const InputT & u,
  const double dt)
{
  StateT x_final;
  x_final <<
    x[0] + x[3] * std::cos(x[2]) * dt + 0.5 * u[0] * std::cos(x[2]) * dt * dt,
    x[1] + x[3] * std::sin(x[2]) * dt + 0.5 * u[0] * std::sin(x[2]) * dt * dt,
    x[2] + u[1] * dt,
    x[3] + u[0] * dt;

  return x_final;
}

DiffDriveRobotModel::InputT DiffDriveRobotModel::applyLimits(const InputT & u)
{
  return u.cwiseMin(input_limits_max_).cwiseMax(input_limits_min_);
}

DiffDriveRobotModel::StateMatrixT DiffDriveRobotModel::getStateMatrix(
  const StateT & x_eq, const InputT & u_eq,
  const double dt)
{
  StateMatrixT state_matrix;
  state_matrix <<
    1, 0, -x_eq[3] * std::sin(x_eq[2]) * dt - 0.5 * u_eq[0] * std::sin(x_eq[2]) * dt * dt,
    std::cos(x_eq[2]) * dt,
    0, 1, +x_eq[3] * std::cos(x_eq[2]) * dt + 0.5 * u_eq[0] * std::cos(x_eq[2]) * dt * dt,
    std::sin(x_eq[2]) * dt,
    0, 0, 1, 0,
    0, 0, 0, 1;

  return state_matrix;
}

DiffDriveRobotModel::ControlMatrixT DiffDriveRobotModel::getControlMatrix(
  const StateT & x_eq, const InputT & u_eq,
  const double dt)
{
  ControlMatrixT control_matrix;
  control_matrix <<
    0.5 * std::cos(x_eq[2]) * dt * dt, 0,
    0.5 * std::sin(x_eq[2]) * dt * dt, 0,
    0, dt,
    dt, 0;

  return control_matrix;
}

Vector3d DiffDriveRobotModel::getTwistCommand(
  const StateT & x_initial,
  const InputT & u,
  const double dt
)
{
  Vector3d twist;
  // velocity_new = velocity_robot + acceleration * dt
  twist[0] = x_initial[3] + u[0] * dt;
  twist[1] = 0.0;
  twist[2] = u[1];
  return twist;
}

DiffDriveRobotModel::InputT DiffDriveRobotModel::getAdditionalCostTerms(
  const StateT & x,
  const InputT & u)
{
  return this->getCurvatureCostTerm(x, u);
}

DiffDriveRobotModel::InputT DiffDriveRobotModel::getCurvatureCostTerm(
  const StateT & x,
  const InputT & u)
{
  InputT curvature_term = InputT::Zero();
  double cost_derivative = (2 * u[1]) / (x[3] * x[3]);
  if (std::isfinite(cost_derivative)) {
    curvature_term[InputDim - 1] = cost_derivative;
  }

  return curvature_coeff_ * curvature_term;
}

DiffDriveRobotModel::StateT
DiffDriveRobotModel::fromFrenetCartesianState(
  const frenet_trajectory_planner::CartesianState & c_state)
{
  StateT x;
  // TODO(CihatAltiparmak) : find the signs of the velocitites as well
  double vel = std::hypot(c_state[1], c_state[4]);
  x << c_state[0],
    c_state[3],
    c_state[6],
    vel;
  return x;
}

}  // namespace ilqr_trajectory_tracker
