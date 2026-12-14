#pragma once

#include <array>
#include <vector>

#include <Eigen/Core>

namespace beetle
{
struct BridgeCut
{
  Eigen::Vector3d point;
  Eigen::Vector3d pitch_axis;
};

struct BridgePointLoad
{
  Eigen::Index module;
  Eigen::Vector3d point;
  Eigen::Vector3d force;
};

struct BridgeRotor
{
  Eigen::Index module;
  Eigen::Vector3d point;
  Eigen::Vector3d zero_direction;
  Eigen::Vector3d tilt_direction;
  double drag;
  double max_thrust;
  double min_angle;
  double max_angle;
};

struct BridgeBalance
{
  // Foot order: left +Y, left -Y, right +Y, right -Y. Each has XYZ force.
  Eigen::VectorXd foot_force;
  Eigen::MatrixXd foot_per_thrust;
  Eigen::VectorXd interface_shear;
  Eigen::VectorXd interface_moment;
  Eigen::MatrixXd shear_per_thrust;
  Eigen::MatrixXd moment_per_thrust;
};

struct BridgeThrustLimits
{
  double min_rotor_thrust;
  double min_support_force;
  double right_friction;
  double max_bending;
  double max_shear;
};

// Rotor i uses two components along its zero-angle and ninety-degree
// directions. Support reactions are eliminated by whole-bridge equilibrium.
bool computeBridgeBalance(const std::array<Eigen::Vector3d, 4>& feet, const std::vector<BridgeCut>& cuts,
                          const std::vector<BridgePointLoad>& loads, const std::vector<BridgeRotor>& rotors,
                          BridgeBalance& model);

// Both stages penalize changes from the last command in the rotor basis.
bool allocateBridgeThrust(const BridgeBalance& model, const std::vector<BridgeRotor>& rotors,
                          const BridgeThrustLimits& limits, const Eigen::VectorXd& previous,
                          double rate_weight, Eigen::VectorXd& target);

Eigen::MatrixXd bridgePitchPerMoment(const Eigen::VectorXd& segment_lengths,
                                   const Eigen::VectorXd& pitch_stiffness);

bool levelBridgeDeck(const BridgeBalance& model, const std::vector<BridgeRotor>& rotors,
                     const BridgeThrustLimits& limits, const Eigen::VectorXd& pitch_at_zero_moment,
                     const Eigen::MatrixXd& pitch_per_moment, double allowed_bending_increase,
                     const Eigen::VectorXd& previous, double rate_weight, Eigen::VectorXd& target);
}
