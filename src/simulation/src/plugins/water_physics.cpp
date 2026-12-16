#include "simulation/water_physics.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/common/Console.hh>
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

bool IsFinitePositive(double _value)
{
  return std::isfinite(_value) && _value > 0.0;
}
}

void WaterPhysics::Configure(
  const gz::sim::Entity &,
  const std::shared_ptr<const sdf::Element> & _sdf,
  gz::sim::EntityComponentManager &,
  gz::sim::EventManager &)
{
  if (!_sdf) {
    gzerr << "WaterPhysics requires SDF configuration.\n";
    return;
  }

  roverModelName_ = SdfValue(_sdf, "rover_model_name", roverModelName_);
  roverBaseLinkName_ = SdfValue(
    _sdf, "rover_base_link_name",
    roverBaseLinkName_);
  waterDensity_ = SdfValue(_sdf, "water_density", waterDensity_);
  gravity_ = SdfValue(_sdf, "gravitational_acceleration", gravity_);
  waterSurfaceHeight_ = SdfValue(
    _sdf, "water_surface_height",
    waterSurfaceHeight_);
  waterBottomHeight_ = SdfValue(
    _sdf, "water_bottom_height",
    waterBottomHeight_);
  waterMinX_ = SdfValue(_sdf, "water_min_x", waterMinX_);
  waterMaxX_ = SdfValue(_sdf, "water_max_x", waterMaxX_);
  waterMinY_ = SdfValue(_sdf, "water_min_y", waterMinY_);
  waterMaxY_ = SdfValue(_sdf, "water_max_y", waterMaxY_);
  roverDimensions_.Set(
    SdfValue(_sdf, "rover_length", roverDimensions_.X()),
    SdfValue(_sdf, "rover_width", roverDimensions_.Y()),
    SdfValue(_sdf, "rover_height", roverDimensions_.Z()));
  hullCenter_.Set(
    SdfValue(_sdf, "hull_center_x", hullCenter_.X()),
    SdfValue(_sdf, "hull_center_y", hullCenter_.Y()),
    SdfValue(_sdf, "hull_center_z", hullCenter_.Z()));
  linearDragCoefficients_.Set(
    SdfValue(_sdf, "surge_damping", linearDragCoefficients_.X()),
    SdfValue(_sdf, "sway_damping", linearDragCoefficients_.Y()),
    SdfValue(_sdf, "heave_damping", linearDragCoefficients_.Z()));
  rotationalDampingCoefficients_.Set(
    SdfValue(_sdf, "roll_damping", rotationalDampingCoefficients_.X()),
    SdfValue(_sdf, "pitch_damping", rotationalDampingCoefficients_.Y()),
    SdfValue(_sdf, "yaw_damping", rotationalDampingCoefficients_.Z()));
  quadraticDragCoefficient_ = SdfValue(
    _sdf, "quadratic_drag_coefficient", quadraticDragCoefficient_);

  const bool validWaterRegion =
    std::isfinite(waterMinX_) && std::isfinite(waterMaxX_) &&
    std::isfinite(waterMinY_) && std::isfinite(waterMaxY_) &&
    waterMinX_ < waterMaxX_ && waterMinY_ < waterMaxY_ &&
    std::isfinite(waterBottomHeight_) &&
    std::isfinite(waterSurfaceHeight_) &&
    waterBottomHeight_ < waterSurfaceHeight_;
  const bool validDrag =
    std::isfinite(linearDragCoefficients_.X()) &&
    std::isfinite(linearDragCoefficients_.Y()) &&
    std::isfinite(linearDragCoefficients_.Z()) &&
    linearDragCoefficients_.X() >= 0.0 &&
    linearDragCoefficients_.Y() >= 0.0 &&
    linearDragCoefficients_.Z() >= 0.0 &&
    std::isfinite(rotationalDampingCoefficients_.X()) &&
    std::isfinite(rotationalDampingCoefficients_.Y()) &&
    std::isfinite(rotationalDampingCoefficients_.Z()) &&
    rotationalDampingCoefficients_.X() >= 0.0 &&
    rotationalDampingCoefficients_.Y() >= 0.0 &&
    rotationalDampingCoefficients_.Z() >= 0.0 &&
    std::isfinite(quadraticDragCoefficient_) &&
    quadraticDragCoefficient_ >= 0.0;
  if (!IsFinitePositive(waterDensity_) || !IsFinitePositive(gravity_) ||
    !IsFinitePositive(roverDimensions_.X()) ||
    !IsFinitePositive(roverDimensions_.Y()) ||
    !IsFinitePositive(roverDimensions_.Z()) || !validWaterRegion ||
    !std::isfinite(hullCenter_.X()) ||
    !std::isfinite(hullCenter_.Y()) ||
    !std::isfinite(hullCenter_.Z()) || !validDrag)
  {
    gzerr << "WaterPhysics received invalid water, rover, or damping "
          << "parameters; plugin will not apply forces.\n";
    return;
  }

  configured_ = true;
}

void WaterPhysics::PreUpdate(
  const gz::sim::UpdateInfo & _info,
  gz::sim::EntityComponentManager & _ecm)
{
  if (_info.paused || !configured_ || !ResolveRoverEntities(_ecm)) {
    return;
  }

  const auto * pose = _ecm.Component<gz::sim::components::WorldPose>(
    roverBaseLinkEntity_);
  if (pose == nullptr) {
    return;
  }

  const double regionFraction = WaterRegionFraction(pose->Data());
  if (regionFraction <= 0.0) {
    submergedVolume_ = 0.0;
    submergedFrontalArea_ = 0.0;
    centerOfBuoyancy_.Set(0.0, 0.0, 0.0);
    return;
  }

  const auto * linearVelocity =
    _ecm.Component<gz::sim::components::WorldLinearVelocity>(
    roverBaseLinkEntity_);
  const auto * angularVelocity =
    _ecm.Component<gz::sim::components::WorldAngularVelocity>(
    roverBaseLinkEntity_);
  const gz::math::Vector3d zero;
  ApplyWaterForces(
    _ecm,
    pose->Data(),
    linearVelocity ? linearVelocity->Data() : zero,
    angularVelocity ? angularVelocity->Data() : zero,
    regionFraction);
}

bool WaterPhysics::ResolveRoverEntities(
  gz::sim::EntityComponentManager & _ecm)
{
  if (_ecm.HasEntity(roverModelEntity_) &&
    _ecm.HasEntity(roverBaseLinkEntity_))
  {
    return true;
  }

  roverModelEntity_ = gz::sim::kNullEntity;
  roverBaseLinkEntity_ = gz::sim::kNullEntity;
  _ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
    [&](const gz::sim::Entity & _entity,
    const gz::sim::components::Model *,
    const gz::sim::components::Name * _name)
    {
      if (_name->Data() != roverModelName_) {
        return true;
      }

      roverModelEntity_ = _entity;
      roverBaseLinkEntity_ =
      gz::sim::Model(_entity).LinkByName(_ecm, roverBaseLinkName_);
      return false;
    });

  if (!_ecm.HasEntity(roverBaseLinkEntity_)) {
    if (!warnedWaitingForRover_) {
      gzmsg << "WaterPhysics waiting for rover model [" << roverModelName_
            << "] and link [" << roverBaseLinkName_ << "].\n";
      warnedWaitingForRover_ = true;
    }
    return false;
  }

  warnedWaitingForRover_ = false;
  return true;
}

double WaterPhysics::WaterRegionFraction(
  const gz::math::Pose3d & _pose) const
{
  const double yaw = _pose.Rot().Yaw();
  const double cosYaw = std::abs(std::cos(yaw));
  const double sinYaw = std::abs(std::sin(yaw));
  const double halfX =
    0.5 * (cosYaw * roverDimensions_.X() +
    sinYaw * roverDimensions_.Y());
  const double halfY =
    0.5 * (sinYaw * roverDimensions_.X() +
    cosYaw * roverDimensions_.Y());
  const double minX = _pose.Pos().X() - halfX;
  const double maxX = _pose.Pos().X() + halfX;
  const double minY = _pose.Pos().Y() - halfY;
  const double maxY = _pose.Pos().Y() + halfY;
  const double overlapX = std::max(
    0.0, std::min(maxX, waterMaxX_) - std::max(minX, waterMinX_));
  const double overlapY = std::max(
    0.0, std::min(maxY, waterMaxY_) - std::max(minY, waterMinY_));
  const double footprintArea = (maxX - minX) * (maxY - minY);
  if (footprintArea <= 0.0) {
    return 0.0;
  }
  return std::clamp(overlapX * overlapY / footprintArea, 0.0, 1.0);
}

void WaterPhysics::ApplyWaterForces(
  gz::sim::EntityComponentManager & _ecm,
  const gz::math::Pose3d & _pose,
  const gz::math::Vector3d & _linearVelocity,
  const gz::math::Vector3d & _angularVelocity,
  double _waterRegionFraction)
{
  const auto & rotation = _pose.Rot();
  const auto worldX = rotation.RotateVector(gz::math::Vector3d::UnitX);
  const auto worldY = rotation.RotateVector(gz::math::Vector3d::UnitY);
  const auto worldZ = rotation.RotateVector(gz::math::Vector3d::UnitZ);
  const double halfVerticalExtent = 0.5 * (
    roverDimensions_.X() * std::abs(worldX.Z()) +
    roverDimensions_.Y() * std::abs(worldY.Z()) +
    roverDimensions_.Z() * std::abs(worldZ.Z()));
  const gz::math::Vector3d hullCenterWorld =
    _pose.Pos() + rotation.RotateVector(hullCenter_);
  const double hullBottom = hullCenterWorld.Z() - halfVerticalExtent;
  const double hullTop = hullCenterWorld.Z() + halfVerticalExtent;
  const double submergedBottom = std::max(hullBottom, waterBottomHeight_);
  const double submergedTop = std::min(hullTop, waterSurfaceHeight_);
  const double submergedHeight = std::max(
    0.0, submergedTop - submergedBottom);
  const double hullVerticalExtent = 2.0 * halfVerticalExtent;
  if (submergedHeight <= 0.0 || hullVerticalExtent <= 0.0) {
    submergedVolume_ = 0.0;
    submergedFrontalArea_ = 0.0;
    centerOfBuoyancy_.Set(0.0, 0.0, 0.0);
    return;
  }

  const double submergedFraction = std::clamp(
    submergedHeight / hullVerticalExtent, 0.0, 1.0);
  submergedVolume_ = roverDimensions_.X() * roverDimensions_.Y() *
    roverDimensions_.Z() * submergedFraction * _waterRegionFraction;
  submergedFrontalArea_ =
    roverDimensions_.Y() * submergedHeight * _waterRegionFraction;

  const gz::math::Vector3d localVelocity =
    rotation.RotateVectorReverse(_linearVelocity);
  const double frontalAreaX = submergedFrontalArea_;
  const double frontalAreaY =
    roverDimensions_.X() * submergedHeight * _waterRegionFraction;
  const double verticalArea =
    roverDimensions_.X() * roverDimensions_.Y() * submergedFraction *
    _waterRegionFraction;
  const gz::math::Vector3d localDrag(
    -linearDragCoefficients_.X() * localVelocity.X() *
    _waterRegionFraction -
    0.5 * waterDensity_ * quadraticDragCoefficient_ *
    frontalAreaX * std::abs(localVelocity.X()) * localVelocity.X(),
    -linearDragCoefficients_.Y() * localVelocity.Y() *
    _waterRegionFraction -
    0.5 * waterDensity_ * quadraticDragCoefficient_ *
    frontalAreaY * std::abs(localVelocity.Y()) * localVelocity.Y(),
    -linearDragCoefficients_.Z() * localVelocity.Z() *
    _waterRegionFraction -
    0.5 * waterDensity_ * quadraticDragCoefficient_ *
    verticalArea * std::abs(localVelocity.Z()) * localVelocity.Z());
  const gz::math::Vector3d forceWorld =
    gz::math::Vector3d(
    0.0, 0.0,
    waterDensity_ * gravity_ * submergedVolume_) +
    rotation.RotateVector(localDrag);

  const gz::math::Vector3d localAngularVelocity =
    rotation.RotateVectorReverse(_angularVelocity);
  const gz::math::Vector3d localTorque(
    -rotationalDampingCoefficients_.X() * localAngularVelocity.X() *
    _waterRegionFraction,
    -rotationalDampingCoefficients_.Y() * localAngularVelocity.Y() *
    _waterRegionFraction,
    -rotationalDampingCoefficients_.Z() * localAngularVelocity.Z() *
    _waterRegionFraction);
  const gz::math::Vector3d torqueWorld =
    rotation.RotateVector(localTorque);

  gz::math::Vector3d centerOfBuoyancyWorld = hullCenterWorld;
  centerOfBuoyancyWorld.Z() = 0.5 * (submergedBottom + submergedTop);
  centerOfBuoyancy_ =
    rotation.RotateVectorReverse(centerOfBuoyancyWorld - _pose.Pos());
  gz::sim::Link(roverBaseLinkEntity_).AddWorldWrench(
    _ecm, forceWorld, torqueWorld, centerOfBuoyancy_);
}
}

GZ_ADD_PLUGIN(
  simulation::WaterPhysics,
  gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(simulation::WaterPhysics, "simulation::WaterPhysics")
