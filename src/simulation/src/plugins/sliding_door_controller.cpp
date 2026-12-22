#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include <gz/common/Console.hh>
#include <gz/msgs/double.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace simulation
{
namespace
{
template<typename T>
T SdfValue(
  const std::shared_ptr<const sdf::Element> & _sdf,
  const std::string & _name,
  const T & _default)
{
  return _sdf->Get<T>(_name, _default).first;
}
}

class SlidingDoorController final : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & _entity,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager &,
    gz::sim::EventManager &) override
  {
    if (!_sdf) {
      gzerr << "SlidingDoorController requires SDF configuration.\n";
      return;
    }

    model_ = gz::sim::Model(_entity);
    jointName_ = SdfValue(_sdf, "joint_name", jointName_);
    commandTopic_ = SdfValue(_sdf, "command_topic", commandTopic_);
    const double initialVelocity =
      SdfValue(_sdf, "initial_velocity", speed_);
    reversalMargin_ =
      SdfValue(_sdf, "reversal_margin", reversalMargin_);
    if (!std::isfinite(initialVelocity) || initialVelocity == 0.0 ||
      !std::isfinite(reversalMargin_) || reversalMargin_ < 0.0)
    {
      gzerr << "SlidingDoorController received invalid velocity or "
            << "reversal margin.\n";
      return;
    }

    speed_ = std::abs(initialVelocity);
    direction_ = initialVelocity > 0.0 ? 1 : -1;
    if (!node_.Subscribe(
        commandTopic_, &SlidingDoorController::OnVelocityCommand, this))
    {
      gzerr << "SlidingDoorController could not subscribe to ["
            << commandTopic_ << "].\n";
      return;
    }

    configured_ = true;
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & _info,
    gz::sim::EntityComponentManager & _ecm) override
  {
    if (_info.paused || !configured_) {
      return;
    }

    if (!joint_.Valid(_ecm)) {
      joint_.ResetEntity(model_.JointByName(_ecm, jointName_));
      if (!joint_.Valid(_ecm)) {
        if (!warnedWaitingForJoint_) {
          gzerr << "SlidingDoorController could not find joint ["
                << jointName_ << "] in model ["
                << model_.Name(_ecm) << "].\n";
          warnedWaitingForJoint_ = true;
        }
        return;
      }
      joint_.EnablePositionCheck(_ecm);
    }

    const auto position = joint_.Position(_ecm);
    const auto positionLimits = joint_.PositionLimits(_ecm);
    const auto velocityLimits = joint_.MaxVelocityLimits(_ecm);
    if (!position || position->empty() || !positionLimits ||
      positionLimits->empty() || !velocityLimits || velocityLimits->empty())
    {
      if (!warnedMissingJointData_) {
        gzmsg << "SlidingDoorController is waiting for joint position and "
              << "limit data for [" << jointName_ << "].\n";
        warnedMissingJointData_ = true;
      }
      return;
    }

    const auto commandSequence =
      commandSequence_.load(std::memory_order_acquire);
    if (commandSequence != lastCommandSequence_) {
      lastCommandSequence_ = commandSequence;
      const double command =
        pendingVelocity_.load(std::memory_order_relaxed);
      if (command == 0.0) {
        running_ = false;
      } else {
        running_ = true;
        direction_ = command > 0.0 ? 1 : -1;
        speed_ = std::abs(command);
      }
    }

    if (!running_) {
      joint_.SetVelocity(_ecm, {0.0});
      return;
    }

    const auto limits = positionLimits->front();
    if (direction_ > 0 &&
      position->front() >= limits.Y() - reversalMargin_)
    {
      direction_ = -1;
    } else if (direction_ < 0 &&
      position->front() <= limits.X() + reversalMargin_)
    {
      direction_ = 1;
    }

    const double velocityLimit = velocityLimits->front();
    joint_.SetVelocity(
      _ecm, {direction_ * std::min(speed_, velocityLimit)});
  }

private:
  void OnVelocityCommand(const gz::msgs::Double & _message)
  {
    const double velocity = _message.data();
    if (!std::isfinite(velocity)) {
      gzerr << "SlidingDoorController received a non-finite velocity.\n";
      return;
    }
    pendingVelocity_.store(velocity, std::memory_order_relaxed);
    commandSequence_.fetch_add(1, std::memory_order_release);
  }

private:
  gz::sim::Model model_{gz::sim::kNullEntity};

private:
  gz::sim::Joint joint_{gz::sim::kNullEntity};

private:
  gz::transport::Node node_;

private:
  std::string jointName_{"door_slide_joint"};

private:
  std::string commandTopic_{"/sliding_door/cmd_vel"};

private:
  std::atomic<double> pendingVelocity_{0.0};

private:
  std::atomic<std::uint64_t> commandSequence_{0};

private:
  std::uint64_t lastCommandSequence_{0};

private:
  double speed_{0.2};

private:
  double reversalMargin_{0.001};

private:
  int direction_{1};

private:
  bool running_{true};

private:
  bool configured_{false};

private:
  bool warnedWaitingForJoint_{false};

private:
  bool warnedMissingJointData_{false};
};
}

GZ_ADD_PLUGIN(
  simulation::SlidingDoorController,
  gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(
  simulation::SlidingDoorController,
  "simulation::SlidingDoorController")
