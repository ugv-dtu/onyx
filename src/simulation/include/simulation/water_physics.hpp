#ifndef SIMULATION__WATER_PHYSICS_HPP_
#define SIMULATION__WATER_PHYSICS_HPP_

#include <cstddef>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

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
  struct CachedLink
  {
    gz::sim::Entity link{gz::sim::kNullEntity};
    std::vector<gz::sim::Entity> collisions;
  };

private:
  bool ResolveRoverEntities(
    gz::sim::EntityComponentManager & _ecm);

private:
  void RebuildRoverCollisionCache(
    gz::sim::EntityComponentManager & _ecm);

private:
  void RebuildOtherLinkCache(
    gz::sim::EntityComponentManager & _ecm);

private:
  void ApplyBuoyancyToOtherLinks(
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
    double _waterRegionFraction,
    double _dt);

  // ---- rover identity ----

private:
  gz::sim::Entity roverModelEntity_{gz::sim::kNullEntity};
  gz::sim::Entity roverBaseLinkEntity_{gz::sim::kNullEntity};
  std::string roverModelName_{"onyx"};
  std::string roverBaseLinkName_{"base_link"};

  // ---- caches ----

private:
  std::vector<CachedLink> otherLinks_;
  std::vector<gz::sim::Entity> roverCollisions_;
  std::vector<std::string> excludedCollisionPrefixes_;
  bool roverCollisionsCached_{false};
  std::size_t lastEntityCount_{0};

  // ---- log / state flags ----

private:
  bool warnedWaitingForRover_{false};
  bool reportedRoverResolved_{false};
  bool velocityChecksEnabled_{false};
  bool reportedWaterForces_{false};
  bool warnedMeshBounds_{false};
  bool configured_{false};
  std::unordered_set<gz::sim::Entity> reportedGenericBuoyancy_;

  // ---- water ----

private:
  double waterDensity_{1000.0};
  double gravity_{9.81};
  double waterSurfaceHeight_{0.4};
  double waterBottomHeight_{0.0};
  double waterMinX_{-7.4848};
  double waterMaxX_{-4.2848};
  double waterMinY_{-9.5};
  double waterMaxY_{-6.5};

  // ---- rover hull ----

private:
  gz::math::Vector3d roverDimensions_{1.41, 1.25, 0.3353};
  gz::math::Vector3d hullCenter_{0.0, 0.0019, 0.4094};
  double roverBodyVolume_{0.007533757962};

  // ---- drag ----

private:
  gz::math::Vector3d linearDragCoefficients_{150.0, 150.0, 1500.0};
  gz::math::Vector3d rotationalDampingCoefficients_{100.0, 100.0, 40.0};
  double quadraticDragCoefficient_{1.35};
  double yawQuadraticDragCoefficient_{24.0};

  // ---- anti-bounce tuning ----

private:
  double buoyancyScale_{0.7};
  double buoyancyRampTime_{0.3};
  double buoyancyRamp_{0.0};
  double heaveVolumeDamping_{500.0};
  double otherLinearDamping_{300.0};
  double otherAngularDamping_{100.0};

  // ---- diagnostics ----

private:
  gz::math::Vector3d centerOfBuoyancy_{0.0, 0.0, 0.0};
  double submergedVolume_{0.0};
  double submergedFrontalArea_{0.0};
};
}  // namespace simulation

#endif  // SIMULATION__WATER_PHYSICS_HPP_
