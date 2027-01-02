#include <beetle/control/beetle_controller.h>
#include <beetle/control/bridge_thrust_allocation.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

#include <diagnostic_msgs/DiagnosticArray.h>

namespace aerial_robot_control
{
namespace
{
constexpr double kPlanPeriod = 0.05;
constexpr double kBridgeStartupGrace = 0.5;
constexpr double kPoseMaxAge = 0.20;
constexpr double kFootOffset = 0.2406;
constexpr double kSoleHeight = -0.063;
constexpr double kDeckHeight = 0.178;
constexpr double kHalfDeck = 0.26;
constexpr double kSupportHeightTolerance = 0.025;
constexpr double kSupportTravelTolerance = 0.035;
constexpr double kMinBankReaction = 20.0;
constexpr double kBendingMargin = 0.10;

bool current(const ros::Time& stamp, const ros::Time& now, double max_age)
{
  const double age = (now - stamp).toSec();
  return !stamp.isZero() && age >= -0.02 && age <= max_age;
}
}

void BeetleUnifiedController::resetBridgeAllocation()
{
  std::lock_guard<std::mutex> lock(allocation_mutex_);
  bridge_plan_ids_.clear();
  target_vectoring_f_.resize(0);
}

void BeetleUnifiedController::publishBridgeThrustLimit()
{
  publishSharedThrustLimit();
}

bool BeetleUnifiedController::acceptBridgeAllocation(const std::vector<uint8_t>& ids,
                                                    const std::vector<double>& force)
{
  std::lock_guard<std::mutex> lock(allocation_mutex_);
  const auto local_ids = navigator_->getAssemblyIds();
  const int stride = rotor_coef_ * motor_num_per_module_;
  if (ids.size() != local_ids.size() || force.size() != stride * ids.size() ||
      !std::equal(ids.begin(), ids.end(), local_ids.begin())) return false;
  const Eigen::Map<const Eigen::VectorXd> command(force.data(), force.size());
  if (!command.allFinite()) return false;
  target_vectoring_f_ = command;
  command_target_rpy_.setValue(0.0, 0.0, navigator_->getTargetRPY().z());
  candidate_yaw_term_ = 0.0;
  extractThrustAndGimbal(target_vectoring_f_, local_ids);
  publishGimbalTracking(local_ids);
  return true;
}

bool BeetleUnifiedController::computeBridgeAllocation(const beetle::BridgeLoad& load, BridgeSample& sample)
{
  std::lock_guard<std::mutex> lock(allocation_mutex_);
  const auto ids = navigator_->getAssemblyIds();
  const ros::Time now = ros::Time::now();
  const auto fail = [&](const char* reason) {
    ROS_WARN_THROTTLE(1.0, "[Beetle Bridge] %s", reason);
    diagnostic_msgs::DiagnosticArray msg;
    msg.header.stamp = now;
    diagnostic_msgs::DiagnosticStatus status;
    status.level = diagnostic_msgs::DiagnosticStatus::ERROR;
    status.name = "bridge_allocation";
    status.message = reason;
    msg.status.push_back(status);
    bridge_diagnostics_pub_.publish(msg);
    return false;
  };
  if (ids.size() < 2 || rotor_coef_ != 2 || !usesConstrainedAllocation() ||
      !std::isfinite(bridge_pitch_stiffness_) || bridge_pitch_stiffness_ <= 0.0 ||
      !std::isfinite(bridge_right_friction_) || bridge_right_friction_ < 0.0 ||
      (!bridge_plan_ids_.empty() && bridge_plan_ids_ != ids)) return fail("invalid bridge configuration");

  // Express the supported structure in a level frame with X along the bridge.
  const double yaw = navigator_->getTargetRPY().z();
  const Eigen::Matrix3d level_from_world = Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  auto& modules = sample.modules;
  modules.resize(ids.size());
  const auto& tf_buffer = navigator_->getTfBuffer();
  try {
    ros::Time common_stamp = now;
    for (int id : ids) {
      const auto frame = navigator_->getMyName() + std::to_string(id) + "/cog";
      const auto tf = tf_buffer.lookupTransform("world", frame, ros::Time(0));
      common_stamp = std::min(common_stamp, tf.header.stamp);
    }
    if (!current(common_stamp, now, kPoseMaxAge)) return fail("stale module pose");
    sample.stamp = common_stamp;
    for (std::size_t i = 0; i < ids.size(); ++i) {
      const auto ns = navigator_->getMyName() + std::to_string(ids[i]);
      const auto root = tf_buffer.lookupTransform("world", ns + "/root", common_stamp);
      const auto cog = tf_buffer.lookupTransform("world", ns + "/cog", common_stamp);
      const auto& q = root.transform.rotation;
      const auto& t = root.transform.translation;
      const auto& c = cog.transform.translation;
      modules[i].root = level_from_world * Eigen::Vector3d(t.x, t.y, t.z);
      modules[i].cog = level_from_world * Eigen::Vector3d(c.x, c.y, c.z);
      modules[i].body_to_level = level_from_world * Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
      if (!modules[i].cog.allFinite() || !modules[i].root.allFinite() ||
          !modules[i].body_to_level.allFinite() || modules[i].body_to_level(0, 0) < 0.9 ||
          !getModuleModelDescriptor(ids[i], modules[i].model)) return fail("invalid module geometry or model");
    }
  } catch (const tf2::TransformException& error) {
    ROS_WARN_THROTTLE(1.0, "[Beetle Bridge] pose TF: %s", error.what());
    return fail("waiting for synchronized module poses");
  }

  std::vector<std::size_t> chain(ids.size());
  std::iota(chain.begin(), chain.end(), 0);
  std::sort(chain.begin(), chain.end(), [&](std::size_t a, std::size_t b) {
    return modules[a].root.x() < modules[b].root.x();
  });
  std::vector<Eigen::Index> section(ids.size());
  std::vector<beetle::BridgeCut> cuts;
  std::vector<double> cut_x;
  Eigen::VectorXd pitch(ids.size()), lengths(ids.size());
  for (std::size_t i = 0; i < chain.size(); ++i) {
    const auto& module = modules[chain[i]];
    section[chain[i]] = i;
    pitch(i) = std::asin(std::clamp(-module.body_to_level(2, 0), -1.0, 1.0));
    if (i == 0) continue;
    const auto& previous = modules[chain[i - 1]];
    if (std::abs(module.root.x() - previous.root.x() - 2.0 * kHalfDeck) > 0.08 ||
        std::abs(module.root.y() - previous.root.y()) > 0.06) return fail("modules do not form a straight bridge");
    cuts.push_back({0.5 * (module.root + previous.root),
                    (module.body_to_level.col(1) + previous.body_to_level.col(1)).normalized()});
    cut_x.push_back(cuts.back().point.x());
  }

  std::array<Eigen::Vector3d, 4> feet;
  for (std::size_t i = 0; i < feet.size(); ++i) {
    const bool left = i < 2;
    const auto& module = modules[left ? chain.front() : chain.back()];
    feet[i] = module.root + module.body_to_level *
        Eigen::Vector3d(left ? -kFootOffset : kFootOffset, i % 2 == 0 ? kFootOffset : -kFootOffset, kSoleHeight);
    if ((!bridge_plan_ids_.empty() &&
         ((feet[i] - bridge_initial_feet_[i]).head<2>().norm() > kSupportTravelTolerance ||
          std::abs(feet[i].z() - bridge_initial_feet_[i].z()) > kSupportHeightTolerance)) ||
        std::abs(feet[i].z() - feet[0].z()) > kSupportHeightTolerance) return fail("support geometry changed");
  }
  double previous_x = 0.5 * (feet[0].x() + feet[1].x());
  for (std::size_t i = 0; i < cuts.size(); ++i) {
    lengths(i) = cut_x[i] - previous_x;
    previous_x = cut_x[i];
  }
  lengths(lengths.size() - 1) = 0.5 * (feet[2].x() + feet[3].x()) - previous_x;
  if (lengths.minCoeff() <= 0.0) return fail("invalid bridge span");

  const double gravity = aerial_robot_estimation::G;
  std::vector<beetle::BridgePointLoad> loads;
  std::vector<beetle::BridgeRotor> rotors;
  const auto masks = buildRotorMask();
  const Eigen::Matrix3d body_from_cog = robot_model_->getCogDesireOrientation<Eigen::Matrix3d>().transpose();
  const double thrust_limit = getAllocationThrustLimit();
  const double min_thrust = pinv_pwm_min_thrust_;
  if (thrust_limit <= min_thrust || masks.size() != static_cast<std::size_t>(motor_num_per_module_)) {
    return fail("invalid rotor bounds");
  }
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const auto& module = modules[i];
    loads.push_back({section[i], module.cog, {0.0, 0.0, -module.model.mass * gravity}});
    for (int r = 0; r < motor_num_per_module_; ++r) {
      const Eigen::Matrix<double, 3, 2> axes = module.body_to_level * body_from_cog * masks[r];
      rotors.push_back({section[i], module.cog + module.body_to_level * module.model.rotor_origins_from_cog[r],
                        axes.col(1), -axes.col(0), module.model.mf_rate * module.model.rotor_direction.at(r + 1),
                        thrust_limit, -alloc_gimbal_limit_rad_, alloc_gimbal_limit_rad_});
    }
  }

  double cart_load_on_deck = 0.0;
  if (load.mass > 0.0) {
    const auto& p = load.pose.position;
    const auto& q = load.pose.orientation;
    const Eigen::Vector3d center = level_from_world * Eigen::Vector3d(p.x, p.y, p.z);
    const Eigen::Vector3d half_axle_spacing = 0.5 * load.wheelbase * level_from_world *
        (Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized() * Eigen::Vector3d::UnitX());
    for (const double sign : {-1.0, 1.0}) {
      const Eigen::Vector3d axle = center + sign * half_axle_spacing;
      const auto i = std::upper_bound(cut_x.begin(), cut_x.end(), axle.x()) - cut_x.begin();
      const auto& module = modules[chain[i]];
      const Eigen::Vector3d local = module.body_to_level.transpose() * (axle - module.root);
      if (std::abs(local.x()) > kHalfDeck + 0.01 || std::abs(local.y()) > kHalfDeck ||
          local.z() < kDeckHeight - 0.02 || local.z() > kDeckHeight + 0.15) continue;
      const Eigen::Vector3d deck_point = module.root + module.body_to_level *
          Eigen::Vector3d(local.x(), local.y(), kDeckHeight);
      const double fraction = sign > 0.0 ? load.front_axle_fraction : 1.0 - load.front_axle_fraction;
      const double axle_load = gravity * load.mass * fraction;
      loads.push_back({i, deck_point, {0.0, 0.0, -axle_load}});
      cart_load_on_deck += axle_load;
    }
  }

  beetle::BridgeBalance balance;
  if (!beetle::computeBridgeBalance(feet, cuts, loads, rotors, balance)) return fail("singular support equilibrium");
  const double unbounded = std::numeric_limits<double>::infinity();
  const beetle::BridgeThrustLimits limits{min_thrust, kMinBankReaction, bridge_right_friction_,
      alloc_interface_torque_limit_ > 0.0 ? alloc_interface_torque_limit_ : unbounded,
      alloc_interface_force_limit_ > 0.0 ? alloc_interface_force_limit_ : unbounded};
  Eigen::VectorXd previous = Eigen::VectorXd::Zero(2 * rotors.size());
  for (std::size_t r = 0; r < rotors.size(); ++r) {
    previous(2 * r) = min_thrust;
    if (!bridge_plan_ids_.empty()) {
      previous(2 * r) = target_vectoring_f_(2 * r + 1);
      previous(2 * r + 1) = -target_vectoring_f_(2 * r);
    }
  }
  Eigen::VectorXd target = previous;
  if (!beetle::allocateBridgeThrust(balance, rotors, limits, previous, alloc_rate_weight_, target)) {
    return fail("no feasible supported allocation");
  }
  const Eigen::MatrixXd pitch_per_moment = beetle::bridgePitchPerMoment(
      lengths, Eigen::VectorXd::Constant(cuts.size(), bridge_pitch_stiffness_));
  const Eigen::VectorXd pitch_offset = pitch - pitch_per_moment *
      (balance.interface_moment + balance.moment_per_thrust * previous);
  const bool refined = beetle::levelBridgeDeck(balance, rotors, limits, pitch_offset, pitch_per_moment,
                                              kBendingMargin, previous, alloc_rate_weight_, target);
  const Eigen::VectorXd reactions = balance.foot_force + balance.foot_per_thrust * target;
  if (reactions(2) + reactions(5) < kMinBankReaction - 1e-3 ||
      reactions(8) + reactions(11) < kMinBankReaction - 1e-3 ||
      std::min({reactions(2), reactions(5), reactions(8), reactions(11)}) < -1e-3) {
    return fail("insufficient support reaction");
  }

  if (bridge_plan_ids_.empty()) bridge_initial_feet_ = feet;
  bridge_plan_ids_ = ids;
  formation_mass_ = std::accumulate(modules.begin(), modules.end(), 0.0,
      [](double mass, const auto& module) { return mass + module.model.mass; });
  target_vectoring_f_.resize(target.size());
  for (std::size_t i = 0; i < rotors.size(); ++i) {
    target_vectoring_f_(2 * i) = -target(2 * i + 1);
    target_vectoring_f_(2 * i + 1) = target(2 * i);
  }
  command_target_rpy_.setValue(0.0, 0.0, yaw);
  candidate_yaw_term_ = 0.0;
  extractThrustAndGimbal(target_vectoring_f_, ids);
  publishGimbalTracking(ids);

  // Only rotor inputs are known to the observer. Both banks and the cart
  // remain external, even when the QP has a valid cart pose.
  sample.mass = formation_mass_;
  sample.world_from_level = level_from_world.transpose();
  sample.cog.setZero();
  for (const auto& module : modules) sample.cog += module.model.mass * module.cog;
  sample.cog /= sample.mass;
  sample.rotor_wrench.setZero();
  for (std::size_t i = 0; i < rotors.size(); ++i) {
    const auto& rotor = rotors[i];
    const Eigen::Vector3d force = target(2 * i) * rotor.zero_direction + target(2 * i + 1) * rotor.tilt_direction;
    sample.rotor_wrench.head<3>() += force;
    sample.rotor_wrench.tail<3>() += (rotor.point - sample.cog).cross(force) + rotor.drag * force;
  }

  diagnostic_msgs::DiagnosticArray msg;
  msg.header.stamp = now;
  diagnostic_msgs::DiagnosticStatus status;
  status.level = diagnostic_msgs::DiagnosticStatus::OK;
  status.name = "bridge_allocation";
  status.message = "active";
  auto value = [&](const std::string& name, double v) {
    diagnostic_msgs::KeyValue item;
    item.key = name;
    item.value = std::to_string(v);
    status.values.push_back(item);
  };
  const Eigen::VectorXd bending = balance.interface_moment + balance.moment_per_thrust * target;
  const Eigen::VectorXd shear = balance.interface_shear + balance.shear_per_thrust * target;
  value("left_support_N", reactions(2) + reactions(5));
  value("right_support_N", reactions(8) + reactions(11));
  value("cart_mass_kg", load.mass);
  value("cart_load_on_deck_N", cart_load_on_deck);
  const tf::Vector3 arm_pos = navigator_->getTargetPos();
  const auto leader = std::find(ids.begin(), ids.end(), navigator_->getMyID()) - ids.begin();
  const Eigen::Vector3d local_drift = level_from_world.transpose() * modules[leader].cog -
      Eigen::Vector3d(arm_pos.x(), arm_pos.y(), arm_pos.z());
  value("arming_delta_x_m", local_drift.x());
  value("arming_delta_y_m", local_drift.y());
  value("arming_delta_z_m", local_drift.z());
  value("leveling_refined", refined);
  for (std::size_t i = 0; i < chain.size(); ++i) value("pitch_rad_" + std::to_string(ids[chain[i]]), pitch(i));
  for (std::size_t i = 0; i < cuts.size(); ++i) {
    value("bending_Nm_" + std::to_string(i + 1), bending(i));
    value("shear_N_" + std::to_string(i + 1), shear(i));
  }
  for (std::size_t i = 0; i < rotors.size(); ++i) value("rotor_N_" + std::to_string(i), target.segment<2>(2 * i).norm());
  msg.status.push_back(status);
  bridge_diagnostics_pub_.publish(msg);
  return true;
}

void BeetleController::bridgeLoadCallback(const beetle::BridgeLoad& msg)
{
  const auto& q = msg.pose.orientation;
  const auto& p = msg.pose.position;
  if ((msg.header.frame_id != "world" && msg.header.frame_id != "/world") ||
      !std::isfinite(msg.mass) || msg.mass <= 0.0 || !std::isfinite(msg.wheelbase) || msg.wheelbase <= 0.0 ||
      !std::isfinite(msg.front_axle_fraction) || msg.front_axle_fraction < 0.0 || msg.front_axle_fraction > 1.0 ||
      !Eigen::Vector3d(p.x, p.y, p.z).allFinite() || !Eigen::Vector4d(q.x, q.y, q.z, q.w).allFinite() ||
      Eigen::Quaterniond(q.w, q.x, q.y, q.z).norm() < 0.5) return;
  std::lock_guard<std::mutex> lock(unified_reference_mutex_);
  bridge_load_ = msg;
}

void BeetleController::observeBridge(const BeetleUnifiedController::BridgeSample& sample)
{
  const auto& prev = previous_bridge_sample_;
  const double dt = (sample.stamp - prev.stamp).toSec();
  if (prev.modules.size() != sample.modules.size() || dt <= 0.0 || dt > 0.10) {
    formation_observer_->reset();
    formation_observer_->setActive(true);
    return;
  }

  // Difference synchronized poses in the fixed arming-yaw frame. Sum the
  // spin and orbital momenta about the instantaneous bridge CoG.
  Eigen::Vector3d linear = Eigen::Vector3d::Zero(), angular = Eigen::Vector3d::Zero();
  for (std::size_t i = 0; i < sample.modules.size(); ++i) {
    const auto& m = sample.modules[i];
    const auto& last = prev.modules[i];
    const Eigen::Vector3d p = m.model.mass * (m.cog - last.cog) / dt;
    const Eigen::AngleAxisd change(last.body_to_level.transpose() * m.body_to_level);
    const Eigen::Vector3d omega = change.axis() * (change.angle() / dt);
    linear += p;
    angular += m.body_to_level * (m.model.inertia * omega) + (m.cog - sample.cog).cross(p);
  }
  // The preceding allocation was held over this measurement interval.
  formation_observer_->updateMomentum(sample.mass, sample.world_from_level,
      sample.world_from_level * linear, angular, Eigen::Vector3d::Zero(), prev.rotor_wrench, dt);
}

void BeetleController::runBridgeControl(bool is_leader)
{
  const ros::Time now = ros::Time::now();
  control_timestamp_ = now.toSec();
  if (bridge_started_.isZero()) bridge_started_ = now;
  // Allow peers to enter HOVER and establish the first reference subscription.
  // Once a command has been sent, apply the normal watchdogs immediately.
  const bool starting = !bridge_command_sent_ && (now - bridge_started_).toSec() < kBridgeStartupGrace;
  bool ready = false;
  BeetleUnifiedController::BridgeSample sample;
  unified_controller_->publishBridgeThrustLimit();
  if (!beetle_navigator_->getBridgePeersActive()) {
    if (!starting) navigator_->requestForceLanding();
    return;
  }
  if (is_leader) {
    beetle::BridgeLoad load;
    {
      std::lock_guard<std::mutex> lock(unified_reference_mutex_);
      load = bridge_load_;
    }
    if (load.mass > 0.0 && !current(load.header.stamp, now, 0.35)) {
      ROS_ERROR_THROTTLE(1.0, "[Beetle Bridge] cart pose expired");
      navigator_->requestForceLanding();
      return;
    }
    ready = !bridge_last_plan_.isZero();
    if (!ready || (now - bridge_last_plan_).toSec() >= kPlanPeriod - 1e-6) {
      ready = unified_controller_->computeBridgeAllocation(load, sample);
      if (ready) bridge_last_plan_ = now;
    }
    if (ready) {
      const Eigen::VectorXd zero = Eigen::VectorXd::Zero(6);
      publishUnifiedReference(zero, zero, zero, zero, zero, 0.0);
    }
  } else {
    ensureUnifiedReferenceSubscription();
    std::lock_guard<std::mutex> lock(unified_reference_mutex_);
    ready = current(unified_cmd_stamp_, now, 0.20) && !bridge_reference_ids_.empty() &&
        unified_controller_->acceptBridgeAllocation(bridge_reference_ids_, bridge_reference_force_);
  }
  if (ready && publishLocalUnifiedCommand()) {
    bridge_command_sent_ = true;
    ++unified_transition_count_;
    publishUnifiedHeartbeat("bridge_command", now.toSec());
    if (is_leader && !sample.stamp.isZero() && sample.stamp != previous_bridge_sample_.stamp) {
      observeBridge(sample);
      previous_bridge_sample_ = std::move(sample);
    }
  } else if (!starting) {
    ROS_ERROR_THROTTLE(1.0, "[Beetle Bridge] no fresh supported command, stopping id=%d", beetle_navigator_->getMyID());
    navigator_->requestForceLanding();
  }
}
}
