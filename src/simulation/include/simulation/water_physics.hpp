#ifndef SIMULATION__WATER_PHYSICS_HPP_
#define SIMULATION__WATER_PHYSICS_HPP_

#include <memory>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

namespace simulation
{
class WaterPhysics final : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & _entity,
    const std::shared_ptr<const sdf::Element> & _sdf,
    gz::sim::EntityComponentManager & _ecm,
    gz::sim::EventManager & _eventMgr) override;

public:
  void PreUpdate(
    const gz::sim::UpdateInfo & _info,
    gz::sim::EntityComponentManager & _ecm) override;

private:
  bool ResolveRoverEntities(
    gz::sim::EntityComponentManager & _ecm);

private:
  double WaterRegionFraction(
    const gz::math::Pose3d & _pose) const;

private:
  void ApplyWaterForces(
    gz::sim::EntityComponentManager & _ecm,
    const gz::math::Pose3d & _pose,
    const gz::math::Vector3d & _linearVelocity,
    const gz::math::Vector3d & _angularVelocity,
    double _waterRegionFraction);

private:
  gz::sim::Entity roverModelEntity_{gz::sim::kNullEntity};

private:
  gz::sim::Entity roverBaseLinkEntity_{gz::sim::kNullEntity};

private:
  std::string roverModelName_{"onyx"};

private:
  std::string roverBaseLinkName_{"base_link"};

private:
  bool warnedWaitingForRover_{false};

private:
  bool configured_{false};

private:
  double waterDensity_{1000.0};

private:
  double gravity_{9.81};

private:
  double waterSurfaceHeight_{0.4};

private:
  double waterBottomHeight_{0.0};

private:
  double waterMinX_{-7.4848};

private:
  double waterMaxX_{-4.2848};

private:
  double waterMinY_{-9.5};

private:
  double waterMaxY_{-6.5};

private:
  gz::math::Vector3d roverDimensions_{1.41, 0.7059, 0.3353};

private:
  gz::math::Vector3d hullCenter_{0.0, 0.0019, 0.1808};

private:
  gz::math::Vector3d linearDragCoefficients_{150.0, 150.0, 1500.0};

private:
  gz::math::Vector3d rotationalDampingCoefficients_{100.0, 100.0, 40.0};

private:
  double quadraticDragCoefficient_{1.0};

private:
  gz::math::Vector3d centerOfBuoyancy_{0.0, 0.0, 0.0};

private:
  double submergedVolume_{0.0};

private:
  double submergedFrontalArea_{0.0};
};
}

#endif
