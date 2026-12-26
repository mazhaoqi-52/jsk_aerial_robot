#include <beetle/control/bridge_thrust_allocation.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include <Eigen/Geometry>
#include <Eigen/LU>
#include <OsqpEigen/OsqpEigen.h>

namespace beetle
{
namespace
{
using Wrench = Eigen::Matrix<double, 6, 1>;

Wrench wrenchAt(const Eigen::Vector3d& point, const Eigen::Vector3d& force)
{
  Wrench wrench;
  wrench << force, point.cross(force);
  return wrench;
}

struct Constraints
{
  Eigen::Index variables;
  std::vector<Eigen::VectorXd> rows;
  std::vector<double> lower, upper;

  void add(const Eigen::VectorXd& row, double min, double max)
  {
    rows.push_back(row);
    lower.push_back(min);
    upper.push_back(max);
  }

  Eigen::VectorXd row() const { return Eigen::VectorXd::Zero(variables); }
};

bool enforceActuatorLimits(const std::vector<BridgeRotor>& rotors, Eigen::VectorXd& thrust)
{
  constexpr double tolerance = 0.005;
  for (std::size_t i = 0; i < rotors.size(); ++i) {
    const auto& rotor = rotors[i];
    const Eigen::Vector2d force = thrust.segment<2>(2 * i);
    const double magnitude = std::min(force.norm(), rotor.max_thrust);
    const double angle = std::clamp(std::atan2(force.y(), force.x()), rotor.min_angle, rotor.max_angle);
    const Eigen::Vector2d bounded(magnitude * std::cos(angle), magnitude * std::sin(angle));
    if ((bounded - force).norm() > tolerance) return false;
    thrust.segment<2>(2 * i) = bounded;
  }
  return true;
}

bool minimizePeak(const BridgeBalance& model, const std::vector<BridgeRotor>& rotors,
                  const BridgeThrustLimits& limits, const Eigen::VectorXd& response,
                  const Eigen::MatrixXd& response_per_thrust, double bending_limit,
                  double shear_limit, const Eigen::VectorXd& previous, double rate_weight,
                  Eigen::VectorXd& target)
{
  const Eigen::Index count = rotors.size();
  const Eigen::Index components = 2 * count;
  if (previous.size() != components || !previous.allFinite() ||
      !std::isfinite(rate_weight) || rate_weight < 0.0) return false;
  const Eigen::Index peak = components;
  Constraints C{peak + 1, {}, {}, {}};
  const double inf = OsqpEigen::INFTY;
  constexpr double kMaxLongitudinalThrust = 2.0;  // N, along the entire bridge
  constexpr double kTiltWeight = 0.04;
  constexpr double pi = 3.14159265358979323846;
  constexpr int facets = 16;
  const double radius_scale = std::cos(pi / facets);

  // Both rotor axes can project onto bridge X when a module pitches.
  auto longitudinal = C.row();
  for (Eigen::Index i = 0; i < count; ++i) {
    longitudinal(2 * i) = rotors[i].zero_direction.x();
    longitudinal(2 * i + 1) = rotors[i].tilt_direction.x();
    auto row = C.row();
    row(2 * i) = 1.0;
    C.add(row, limits.min_rotor_thrust, inf);
    // An inscribed polygon gives a conservative upper bound on the
    // Euclidean magnitude while retaining both components of the rotor force.
    for (int facet = 0; facet < facets; ++facet) {
      const double angle = 2.0 * pi * (facet + 0.5) / facets;
      row(2 * i) = std::cos(angle);
      row(2 * i + 1) = std::sin(angle);
      C.add(row, -inf, rotors[i].max_thrust * radius_scale);
    }
    row.setZero();
    row(2 * i) = std::sin(rotors[i].min_angle);
    row(2 * i + 1) = -std::cos(rotors[i].min_angle);
    C.add(row, -inf, 0.0);
    row(2 * i) = -std::sin(rotors[i].max_angle);
    row(2 * i + 1) = std::cos(rotors[i].max_angle);
    C.add(row, -inf, 0.0);
  }

  for (Eigen::Index bank = 0; bank < 2; ++bank) {
    const Eigen::Index z = 6 * bank + 2;
    auto row = C.row();
    row.head(components) = model.foot_per_thrust.row(z) + model.foot_per_thrust.row(z + 3);
    C.add(row, limits.min_support_force - model.foot_force(z) - model.foot_force(z + 3), inf);
  }
  for (Eigen::Index foot = 0; foot < 4; ++foot) {
    const Eigen::Index z = 3 * foot + 2;
    auto row = C.row();
    row.head(components) = model.foot_per_thrust.row(z);
    C.add(row, -model.foot_force(z), inf);
    const Eigen::Vector2d friction(foot < 2 ? 0.8 : limits.right_friction, 0.8);
    for (Eigen::Index axis = 0; axis < 2; ++axis) {
      const Eigen::Index index = 3 * foot + axis;
      for (double sign : {-1.0, 1.0}) {
        row.head(components) = sign * model.foot_per_thrust.row(index) -
                               friction(axis) * model.foot_per_thrust.row(z);
        C.add(row, -inf, friction(axis) * model.foot_force(z) - sign * model.foot_force(index));
      }
    }
  }
  for (Eigen::Index i = 0; i < response.size(); ++i) {
    auto row = C.row();
    row.head(components) = response_per_thrust.row(i);
    row(peak) = -1.0;
    C.add(row, -inf, -response(i));
    row.head(components) *= -1.0;
    C.add(row, -inf, response(i));
  }
  for (Eigen::Index i = 0; i < model.interface_moment.size(); ++i) {
    auto row = C.row();
    row.head(components) = model.moment_per_thrust.row(i);
    C.add(row, -bending_limit - model.interface_moment(i), bending_limit - model.interface_moment(i));
    row.head(components) = model.shear_per_thrust.row(i);
    C.add(row, -shear_limit - model.interface_shear(i), shear_limit - model.interface_shear(i));
  }

  C.add(longitudinal, -kMaxLongitudinalThrust, kMaxLongitudinalThrust);

  Eigen::SparseMatrix<double> hessian(C.variables, C.variables);
  Eigen::VectorXd gradient = Eigen::VectorXd::Zero(C.variables);
  // OSQP uses 0.5 * f' P f + q' f. The peak variable is not a rotor component.
  for (Eigen::Index i = 0; i < count; ++i) {
    hessian.insert(2 * i, 2 * i) = 5e-3 + rate_weight;
    hessian.insert(2 * i + 1, 2 * i + 1) = 5e-3 + rate_weight + kTiltWeight;
  }
  gradient.head(components) = -rate_weight * previous;
  gradient(peak) = 1.0;
  Eigen::MatrixXd dense(C.rows.size(), C.variables);
  for (std::size_t i = 0; i < C.rows.size(); ++i) dense.row(i) = C.rows[i];
  const Eigen::SparseMatrix<double> sparse = dense.sparseView();
  Eigen::VectorXd lower = Eigen::Map<Eigen::VectorXd>(C.lower.data(), C.lower.size());
  Eigen::VectorXd upper = Eigen::Map<Eigen::VectorXd>(C.upper.data(), C.upper.size());

  OsqpEigen::Solver solver;
  solver.settings()->setVerbosity(false);
  solver.settings()->setWarmStart(true);
  solver.settings()->setPolish(true);
  solver.settings()->setMaxIteraction(9000);
  solver.settings()->setAbsoluteTolerance(1e-5);
  // Keep relative residuals below the 1 mN reaction check under heavy loads.
  solver.settings()->setRelativeTolerance(2e-6);
  solver.data()->setNumberOfVariables(C.variables);
  solver.data()->setNumberOfConstraints(C.rows.size());
  if (!solver.data()->setHessianMatrix(hessian) || !solver.data()->setGradient(gradient) ||
      !solver.data()->setLinearConstraintsMatrix(sparse) || !solver.data()->setLowerBound(lower) ||
      !solver.data()->setUpperBound(upper) || !solver.initSolver()) return false;

  Eigen::VectorXd seed = Eigen::VectorXd::Zero(C.variables);
  if (target.size() == components && target.allFinite()) seed.head(components) = target;
  seed(peak) = (response + response_per_thrust * seed.head(components)).cwiseAbs().maxCoeff();
  if (!solver.setPrimalVariable(seed)) return false;
  const auto& workspace = solver.workspace();
  if (osqp_solve(workspace.get()) != 0) return false;
  const auto status = workspace->info->status_val;
  if (status != OSQP_SOLVED && status != OSQP_SOLVED_INACCURATE) return false;

  const Eigen::VectorXd solution = Eigen::Map<const Eigen::VectorXd>(workspace->solution->x, C.variables);
  if (solution.size() != C.variables || !solution.allFinite()) return false;
  Eigen::VectorXd candidate = solution.head(components);
  // Project millinewton-scale solver residuals onto the exact actuator limits,
  // then check the physical reactions and the protected section loads again.
  if (!enforceActuatorLimits(rotors, candidate)) return false;
  const Eigen::VectorXd feet = model.foot_force + model.foot_per_thrust * candidate;
  constexpr double tolerance = 1e-3;
  if (std::abs(longitudinal.head(components).dot(candidate)) > kMaxLongitudinalThrust + tolerance) return false;
  if (feet(2) + feet(5) < limits.min_support_force - tolerance ||
      feet(8) + feet(11) < limits.min_support_force - tolerance) return false;
  for (Eigen::Index foot = 0; foot < 4; ++foot) {
    const double normal = feet(3 * foot + 2);
    if (normal < -tolerance ||
        std::abs(feet(3 * foot)) > (foot < 2 ? 0.8 : limits.right_friction) * normal + tolerance ||
        std::abs(feet(3 * foot + 1)) > 0.8 * normal + tolerance) return false;
  }
  if ((model.interface_moment + model.moment_per_thrust * candidate).cwiseAbs().maxCoeff() > bending_limit + tolerance ||
      (model.interface_shear + model.shear_per_thrust * candidate).cwiseAbs().maxCoeff() > shear_limit + tolerance) {
    return false;
  }
  target = candidate;
  return true;
}
}

bool computeBridgeBalance(const std::array<Eigen::Vector3d, 4>& feet, const std::vector<BridgeCut>& cuts,
                          const std::vector<BridgePointLoad>& loads, const std::vector<BridgeRotor>& rotors,
                          BridgeBalance& model)
{
  const Eigen::Index components = 2 * rotors.size();
  const Eigen::Vector3d origin = (feet[0] + feet[1] + feet[2] + feet[3]) / 4.0;
  // Four foot normals, a longitudinal reaction at the left bank, and one
  // lateral reaction per bank. Horizontal reactions are split across that bank's feet.
  Eigen::Matrix<double, 12, 7> distribution = Eigen::Matrix<double, 12, 7>::Zero();
  for (Eigen::Index i = 0; i < 4; ++i) {
    distribution(3 * i + 2, i) = 1.0;
    if (i < 2) distribution(3 * i, 4) = 0.5;
    distribution(3 * i + 1, i < 2 ? 5 : 6) = 0.5;
  }
  Eigen::Matrix<double, 6, 12> foot_wrenches;
  for (Eigen::Index i = 0; i < 4; ++i) {
    for (Eigen::Index axis = 0; axis < 3; ++axis) {
      foot_wrenches.col(3 * i + axis) =
          wrenchAt(feet[i] - origin, Eigen::Vector3d::Unit(axis));
    }
  }
  Eigen::Matrix<double, 7, 7> equilibrium;
  equilibrium.topRows<6>() = foot_wrenches * distribution;
  // Allocate the roll load equally between the two banks. This closes the
  // one remaining normal-force indeterminacy without inventing an axial preload.
  equilibrium.bottomRows<1>() << 1.0, -1.0, -1.0, 1.0, 0.0, 0.0, 0.0;
  const Eigen::FullPivLU<Eigen::Matrix<double, 7, 7>> factor(equilibrium);
  if (!factor.isInvertible()) return false;

  Eigen::MatrixXd external = Eigen::MatrixXd::Zero(7, 1 + components);
  for (const auto& load : loads) external.col(0).head<6>() += wrenchAt(load.point - origin, load.force);
  for (std::size_t i = 0; i < rotors.size(); ++i) {
    const auto& rotor = rotors[i];
    for (Eigen::Index component = 0; component < 2; ++component) {
      const Eigen::Vector3d& direction = component == 0 ? rotor.zero_direction : rotor.tilt_direction;
      Wrench wrench = wrenchAt(rotor.point - origin, direction);
      wrench.tail<3>() += rotor.drag * direction;
      external.col(1 + 2 * i + component).head<6>() = wrench;
    }
  }
  const Eigen::MatrixXd reactions = -distribution * factor.solve(external);
  if (!reactions.allFinite()) return false;
  model.foot_force = reactions.col(0);
  model.foot_per_thrust = reactions.rightCols(components);

  model.interface_shear.resize(cuts.size());
  model.interface_moment.resize(cuts.size());
  model.shear_per_thrust.resize(cuts.size(), components);
  model.moment_per_thrust.resize(cuts.size(), components);
  const Eigen::MatrixXd left_support = foot_wrenches.leftCols<6>() * reactions.topRows<6>();
  for (std::size_t i = 0; i < cuts.size(); ++i) {
    Eigen::MatrixXd section = left_support;
    for (const auto& load : loads) {
      if (load.module <= static_cast<Eigen::Index>(i)) section.col(0) += wrenchAt(load.point - origin, load.force);
    }
    for (std::size_t r = 0; r < rotors.size(); ++r) {
      if (rotors[r].module <= static_cast<Eigen::Index>(i)) {
        section.middleCols(1 + 2 * r, 2) += external.block(0, 1 + 2 * r, 6, 2);
      }
    }
    const Eigen::RowVectorXd shear = section.row(2);
    const Eigen::Vector3d moment_shift = cuts[i].pitch_axis.cross(cuts[i].point - origin);
    const Eigen::RowVectorXd moment =
        cuts[i].pitch_axis.transpose() * section.bottomRows<3>() -
        moment_shift.transpose() * section.topRows<3>();
    model.interface_shear(i) = shear(0);
    model.interface_moment(i) = moment(0);
    model.shear_per_thrust.row(i) = shear.tail(components);
    model.moment_per_thrust.row(i) = moment.tail(components);
  }
  return model.interface_moment.allFinite() && model.interface_shear.allFinite();
}

bool allocateBridgeThrust(const BridgeBalance& model, const std::vector<BridgeRotor>& rotors,
                          const BridgeThrustLimits& limits, const Eigen::VectorXd& previous,
                          double rate_weight, Eigen::VectorXd& target)
{
  return minimizePeak(model, rotors, limits, model.interface_moment, model.moment_per_thrust,
                      limits.max_bending, limits.max_shear, previous, rate_weight, target);
}

Eigen::MatrixXd bridgePitchPerMoment(const Eigen::VectorXd& segment_lengths,
                                   const Eigen::VectorXd& pitch_stiffness)
{
  Eigen::MatrixXd pitch_per_moment = Eigen::MatrixXd::Zero(segment_lengths.size(), pitch_stiffness.size());
  for (Eigen::Index joint = 0; joint < pitch_stiffness.size(); ++joint) {
    pitch_per_moment.row(joint + 1) = pitch_per_moment.row(joint);
    pitch_per_moment(joint + 1, joint) = -1.0 / pitch_stiffness(joint);
  }
  const Eigen::RowVectorXd offset = segment_lengths.transpose() * pitch_per_moment / segment_lengths.sum();
  pitch_per_moment.rowwise() -= offset;
  return pitch_per_moment;
}

bool levelBridgeDeck(const BridgeBalance& model, const std::vector<BridgeRotor>& rotors,
                     const BridgeThrustLimits& limits, const Eigen::VectorXd& pitch_at_zero_moment,
                     const Eigen::MatrixXd& pitch_per_moment, double allowed_bending_increase,
                     const Eigen::VectorXd& previous, double rate_weight, Eigen::VectorXd& target)
{
  const double bending_limit = std::min(limits.max_bending, allowed_bending_increase +
      (model.interface_moment + model.moment_per_thrust * target).cwiseAbs().maxCoeff());
  const double shear_limit = std::min(limits.max_shear,
      (model.interface_shear + model.shear_per_thrust * target).cwiseAbs().maxCoeff());
  constexpr double rad_to_deg = 57.29577951308232;
  const Eigen::VectorXd offset = pitch_at_zero_moment + pitch_per_moment * model.interface_moment;
  const Eigen::MatrixXd response = pitch_per_moment * model.moment_per_thrust;
  Eigen::VectorXd leveled = target;
  if (!minimizePeak(model, rotors, limits, rad_to_deg * offset, rad_to_deg * response,
                    bending_limit, shear_limit, previous, rate_weight, leveled)) return false;
  if ((offset + response * leveled).cwiseAbs().maxCoeff() >=
      (offset + response * target).cwiseAbs().maxCoeff() - 1e-5) return false;
  target = leveled;
  return true;
}
}
