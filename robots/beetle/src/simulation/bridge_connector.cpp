#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ros/ros.h>
#include <std_srvs/Trigger.h>

#include <string>
#include <utility>
#include <vector>

namespace gazebo {

class BeetleBridgeConnector : public ModelPlugin {
public:
  void Load(physics::ModelPtr support, sdf::ElementPtr config) override
  {
    if (!ros::isInitialized()) {
      gzerr << "The Beetle bridge connector requires gazebo_ros.\n";
      return;
    }

    world_ = support->GetWorld();
    spacing_ = config->Get<double>("spacing");
    stiffness_ = config->Get<double>("pitch_stiffness");
    damping_ = config->Get<double>("pitch_damping");
    pitch_limit_ = config->Get<double>("pitch_limit");
    for (auto module = config->GetElement("module"); module; module = module->GetNextElement("module")) {
      names_.push_back(module->Get<std::string>());
    }
    ros::NodeHandle node("/beetle_bridge");
    attach_service_ = node.advertiseService("attach_interfaces", &BeetleBridgeConnector::attach, this);
  }

private:
  bool attach(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    boost::recursive_mutex::scoped_lock lock(*world_->Physics()->GetPhysicsUpdateMutex());
    if (attached_) {
      response.success = true;
      response.message = "Bridge pitch joints are already attached";
      return true;
    }
    if (!world_->IsPaused()) {
      response.message = "Pause Gazebo before attaching the bridge pitch joints";
      return true;
    }

    std::vector<physics::ModelPtr> models;
    std::vector<physics::LinkPtr> roots;
    for (const auto& name : names_) {
      const auto model = world_->ModelByName(name);
      const auto root = model ? model->GetLink("root") : physics::LinkPtr{};
      if (!root) {
        response.message = "Bridge connector could not find " + name + "::root";
        return true;
      }
      models.push_back(model);
      roots.push_back(root);
    }

    std::vector<std::pair<physics::ModelPtr, std::string>> created;
    for (std::size_t i = 1; i < roots.size(); ++i) {
      const std::string name = "bridge_interface_" + std::to_string(i);
      const auto& parent = models[i - 1];
      const auto joint = parent->CreateJoint(name, "revolute", roots[i - 1], roots[i]);
      if (!joint) {
        for (const auto& entry : created) entry.first->RemoveJoint(entry.second);
        response.message = "Could not create bridge pitch joint " + name;
        return true;
      }
      created.emplace_back(parent, name);
      joint->Init();
      const auto child_pose = roots[i]->WorldPose();
      const auto anchor = child_pose.Pos() + child_pose.Rot().RotateVector({-spacing_ / 2.0, 0.0, 0.0});
      joint->SetAnchor(0, anchor);
      joint->SetAxis(0, ignition::math::Vector3d::UnitY);
      joint->SetLowerLimit(0, -pitch_limit_);
      joint->SetUpperLimit(0, pitch_limit_);
      joint->SetStiffnessDamping(0, stiffness_, damping_, 0.0);
    }
    attached_ = true;
    response.success = true;
    response.message = "Bridge pitch joints attached";
    return true;
  }

  physics::WorldPtr world_;
  ros::ServiceServer attach_service_;
  std::vector<std::string> names_;
  double spacing_;
  double stiffness_;
  double damping_;
  double pitch_limit_;
  bool attached_ = false;
};

GZ_REGISTER_MODEL_PLUGIN(BeetleBridgeConnector)

}  // namespace gazebo
