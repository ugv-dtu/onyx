#include "simulation/water_physics.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/math/AxisAlignedBox.hh>
#include <gz/math/Box.hh>
#include <gz/math/Plane.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Static.hh>

#include <sdf/Box.hh>
#include <sdf/Capsule.hh>
#include <sdf/Cone.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Element.hh>
#include <sdf/Ellipsoid.hh>
#include <sdf/Geometry.hh>
#include <sdf/Mesh.hh>
#include <sdf/Sphere.hh>
#include <sdf/parser.hh>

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

bool IsFiniteNonNegative(double _value)
{
  return std::isfinite(_value) && _value >= 0.0;
}

struct Displacement
{
  double volume{0.0};
  gz::math::Vector3d center;
  gz::math::Vector3d bounds;
};

// Raw (unscaled) mesh bounds cache keyed by resolved file path.
using MeshBounds = std::optional<
  std::pair<gz::math::Vector3d, gz::math::Vector3d>>;

const MeshBounds & CachedMeshBounds(const std::string & _path)
{
  static std::unordered_map<std::string, MeshBounds> cache;

  auto it = cache.find(_path);
  if (it != cache.end()) {
    return it->second;
  }

  MeshBounds result;
  const auto * mesh = gz::common::MeshManager::Instance()->Load(_path);

  if (mesh) {
    result = std::make_pair(mesh->Min(), mesh->Max());
  }

  return cache.emplace(_path, result).first->second;
}

// Submerged volume of a primitive collision shape.
template<typename Shape>
std::optional<Displacement> CalculateDisplacement(
  const Shape & _shape,
  const gz::math::Pose3d & _pose,
  const gz::math::Vector3d & _bounds,
  double _waterBottom,
  double _waterSurface)
{
  const auto localUp =
    _pose.Rot().RotateVectorReverse(gz::math::Vector3d::UnitZ);

  const gz::math::Plane<double> topPlane(
    localUp, _waterSurface - _pose.Pos().Z());

  const gz::math::Plane<double> bottomPlane(
    localUp, _waterBottom - _pose.Pos().Z());

  const double topVolume = _shape.VolumeBelow(topPlane);
  const double bottomVolume = _shape.VolumeBelow(bottomPlane);

  const double volume = std::clamp(
    topVolume - bottomVolume, 0.0, _shape.Volume());

  if (volume <= 0.0) {
    return std::nullopt;
  }

  const auto topCenter = _shape.CenterOfVolumeBelow(topPlane);
  const auto bottomCenter = _shape.CenterOfVolumeBelow(bottomPlane);

  if (!topCenter) {
    return std::nullopt;
  }

  auto localMoment = *topCenter * topVolume;

  if (bottomCenter) {
    localMoment -= *bottomCenter * bottomVolume;
  }

  const auto localCenter = localMoment / volume;

  return Displacement{
    volume,
    _pose.Pos() + _pose.Rot().RotateVector(localCenter),
    _bounds
  };
}

bool IsStaticLink(
  gz::sim::Entity _link,
  const gz::sim::EntityComponentManager & _ecm)
{
  auto current = _link;

  while (const auto * parent =
    _ecm.Component<gz::sim::components::ParentEntity>(current))
  {
    current = parent->Data();

    const auto * isStatic =
      _ecm.Component<gz::sim::components::Static>(current);

    if (isStatic && isStatic->Data()) {
      return true;
    }
  }

  return false;
}

bool IsRoverLink(
  gz::sim::Entity _link,
  const gz::sim::EntityComponentManager & _ecm,
  const std::string & _roverModelName)
{
  auto current = _link;

  while (const auto * parent =
    _ecm.Component<gz::sim::components::ParentEntity>(current))
  {
    current = parent->Data();

    if (_ecm.Component<gz::sim::components::Model>(current) == nullptr) {
      continue;
    }

    const auto * name =
      _ecm.Component<gz::sim::components::Name>(current);

    if (name && name->Data() == _roverModelName) {
      return true;
    }
  }

  return false;
}

// Fraction of an oriented box's XY footprint inside the water region.
// _center is the world position of the box centre.
double ComputeWaterRegionFraction(
  const gz::math::Quaterniond & _rot,
  const gz::math::Vector3d & _center,
  const gz::math::Vector3d & _bounds,
  double _minX, double _maxX,
  double _minY, double _maxY)
{
  const auto worldX = _rot.RotateVector(gz::math::Vector3d::UnitX);
  const auto worldY = _rot.RotateVector(gz::math::Vector3d::UnitY);
  const auto worldZ = _rot.RotateVector(gz::math::Vector3d::UnitZ);

  const double halfX = 0.5 * (
    std::abs(worldX.X()) * _bounds.X() +
    std::abs(worldY.X()) * _bounds.Y() +
    std::abs(worldZ.X()) * _bounds.Z());

  const double halfY = 0.5 * (
    std::abs(worldX.Y()) * _bounds.X() +
    std::abs(worldY.Y()) * _bounds.Y() +
    std::abs(worldZ.Y()) * _bounds.Z());

  const double minX = _center.X() - halfX;
  const double maxX = _center.X() + halfX;
  const double minY = _center.Y() - halfY;
  const double maxY = _center.Y() + halfY;

  const double overlapX = std::max(
    0.0, std::min(maxX, _maxX) - std::max(minX, _minX));

  const double overlapY = std::max(
    0.0, std::min(maxY, _maxY) - std::max(minY, _minY));

  const double footprintArea = (maxX - minX) * (maxY - minY);

  if (footprintArea <= 0.0) {
    return 0.0;
  }

  return std::clamp(overlapX * overlapY / footprintArea, 0.0, 1.0);
}

// Submerged displacement for supported collision geometries.
std::optional<Displacement> CollisionDisplacement(
  const sdf::Geometry & _geometry,
  const gz::math::Pose3d & _pose,
  double _waterBottom,
  double _waterSurface,
  bool & _usedMeshBounds)
{
  switch (_geometry.Type()) {
    case sdf::GeometryType::BOX:
      {
        const auto & s = _geometry.BoxShape()->Shape();
        return CalculateDisplacement(
          s, _pose, s.Size(), _waterBottom, _waterSurface);
      }

    case sdf::GeometryType::CAPSULE:
      {
        const auto & s = _geometry.CapsuleShape()->Shape();
        const double d = 2.0 * s.Radius();
        return CalculateDisplacement(
          s, _pose,
          gz::math::Vector3d(d, d, s.Length() + d),
          _waterBottom, _waterSurface);
      }

    case sdf::GeometryType::CONE:
      {
        const auto & s = _geometry.ConeShape()->Shape();
        const double d = 2.0 * s.Radius();
        return CalculateDisplacement(
          s, _pose,
          gz::math::Vector3d(d, d, s.Length()),
          _waterBottom, _waterSurface);
      }

    case sdf::GeometryType::CYLINDER:
      {
        const auto & s = _geometry.CylinderShape()->Shape();
        const double d = 2.0 * s.Radius();
        return CalculateDisplacement(
          s, _pose,
          gz::math::Vector3d(d, d, s.Length()),
          _waterBottom, _waterSurface);
      }

    case sdf::GeometryType::ELLIPSOID:
      {
        const auto & s = _geometry.EllipsoidShape()->Shape();
        return CalculateDisplacement(
          s, _pose, 2.0 * s.Radii(), _waterBottom, _waterSurface);
      }

    case sdf::GeometryType::SPHERE:
      {
        const auto & s = _geometry.SphereShape()->Shape();
        const double d = 2.0 * s.Radius();
        return CalculateDisplacement(
          s, _pose, gz::math::Vector3d(d, d, d),
          _waterBottom, _waterSurface);
      }

    case sdf::GeometryType::MESH:
      {
        const auto * meshShape = _geometry.MeshShape();

        if (!meshShape) {
          return std::nullopt;
        }

        auto filePath = meshShape->FilePath();

        if (filePath.empty()) {
          filePath = sdf::findFile(meshShape->Uri());
        }

        if (filePath.empty()) {
          return std::nullopt;
        }

        const auto & raw = CachedMeshBounds(filePath);

        if (!raw) {
          return std::nullopt;
        }

        const auto scale = meshShape->Scale();

        const gz::math::Vector3d a(
          raw->first.X() * scale.X(),
          raw->first.Y() * scale.Y(),
          raw->first.Z() * scale.Z());

        const gz::math::Vector3d b(
          raw->second.X() * scale.X(),
          raw->second.Y() * scale.Y(),
          raw->second.Z() * scale.Z());

        const gz::math::AxisAlignedBox meshBounds(
          gz::math::Vector3d(
            std::min(a.X(), b.X()),
            std::min(a.Y(), b.Y()),
            std::min(a.Z(), b.Z())),
          gz::math::Vector3d(
            std::max(a.X(), b.X()),
            std::max(a.Y(), b.Y()),
            std::max(a.Z(), b.Z())));

        const auto meshPose = _pose *
          gz::math::Pose3d(meshBounds.Center(), gz::math::Quaterniond());

        _usedMeshBounds = true;

        const gz::math::Boxd box(meshBounds.Size());

        return CalculateDisplacement(
          box, meshPose, meshBounds.Size(),
          _waterBottom, _waterSurface);
      }

    default:
      return std::nullopt;
  }
}

}  // namespace


// ------------------------------------------------------------
// CONFIGURATION
// ------------------------------------------------------------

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

  roverModelName_ =
    SdfValue(_sdf, "rover_model_name", roverModelName_);
  roverBaseLinkName_ =
    SdfValue(_sdf, "rover_base_link_name", roverBaseLinkName_);

  waterDensity_ = SdfValue(_sdf, "water_density", waterDensity_);
  gravity_ = SdfValue(_sdf, "gravitational_acceleration", gravity_);

  waterSurfaceHeight_ =
    SdfValue(_sdf, "water_surface_height", waterSurfaceHeight_);
  waterBottomHeight_ =
    SdfValue(_sdf, "water_bottom_height", waterBottomHeight_);
  roverBodyVolume_ =
    SdfValue(_sdf, "rover_body_volume", roverBodyVolume_);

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

  quadraticDragCoefficient_ =
    SdfValue(
    _sdf, "quadratic_drag_coefficient",
    quadraticDragCoefficient_);

  yawQuadraticDragCoefficient_ =
    SdfValue(_sdf, "yaw_quadratic_drag", yawQuadraticDragCoefficient_);

  buoyancyScale_ = SdfValue(_sdf, "buoyancy_scale", buoyancyScale_);
  buoyancyRampTime_ =
    SdfValue(_sdf, "buoyancy_ramp_time", buoyancyRampTime_);
  heaveVolumeDamping_ =
    SdfValue(_sdf, "heave_volume_damping", heaveVolumeDamping_);
  otherLinearDamping_ =
    SdfValue(_sdf, "other_linear_damping", otherLinearDamping_);
  otherAngularDamping_ =
    SdfValue(_sdf, "other_angular_damping", otherAngularDamping_);

  // Rover collisions whose names start with one of these prefixes
  // contribute no buoyancy (wheels, sensors, turret...).
  excludedCollisionPrefixes_.clear();
  for (auto e = _sdf->FindElement("exclude_collision");
    e; e = e->GetNextElement("exclude_collision"))
  {
    excludedCollisionPrefixes_.push_back(e->Get<std::string>());
  }

  const bool validWaterRegion =
    std::isfinite(waterMinX_) && std::isfinite(waterMaxX_) &&
    std::isfinite(waterMinY_) && std::isfinite(waterMaxY_) &&
    std::isfinite(waterSurfaceHeight_) &&
    std::isfinite(waterBottomHeight_) &&
    waterMinX_ < waterMaxX_ &&
    waterMinY_ < waterMaxY_ &&
    waterBottomHeight_ < waterSurfaceHeight_;

  const bool validDrag =
    IsFiniteNonNegative(linearDragCoefficients_.X()) &&
    IsFiniteNonNegative(linearDragCoefficients_.Y()) &&
    IsFiniteNonNegative(linearDragCoefficients_.Z()) &&
    IsFiniteNonNegative(rotationalDampingCoefficients_.X()) &&
    IsFiniteNonNegative(rotationalDampingCoefficients_.Y()) &&
    IsFiniteNonNegative(rotationalDampingCoefficients_.Z()) &&
    IsFiniteNonNegative(quadraticDragCoefficient_) &&
    IsFiniteNonNegative(yawQuadraticDragCoefficient_) &&
    IsFiniteNonNegative(heaveVolumeDamping_) &&
    IsFiniteNonNegative(otherLinearDamping_) &&
    IsFiniteNonNegative(otherAngularDamping_) &&
    IsFiniteNonNegative(buoyancyScale_) &&
    IsFiniteNonNegative(buoyancyRampTime_);

  if (!IsFinitePositive(waterDensity_) ||
    !IsFinitePositive(gravity_) ||
    !IsFinitePositive(roverBodyVolume_) ||
    !IsFinitePositive(roverDimensions_.X()) ||
    !IsFinitePositive(roverDimensions_.Y()) ||
    !IsFinitePositive(roverDimensions_.Z()) ||
    !validWaterRegion ||
    !validDrag)
  {
    gzerr << "WaterPhysics received invalid parameters. "
          << "Plugin will not apply forces.\n";
    return;
  }

  configured_ = true;

  gzmsg << "WaterPhysics configured successfully.\n";
}


// ------------------------------------------------------------
// PRE UPDATE
// ------------------------------------------------------------

void WaterPhysics::PreUpdate(
  const gz::sim::UpdateInfo & _info,
  gz::sim::EntityComponentManager & _ecm)
{
  if (_info.paused || !configured_) {
    return;
  }

  const double dt = std::chrono::duration<double>(_info.dt).count();

  // Entities added or removed: refresh the caches.
  if (_ecm.EntityCount() != lastEntityCount_) {
    RebuildOtherLinkCache(_ecm);
    roverCollisionsCached_ = false;
    lastEntityCount_ = _ecm.EntityCount();
  }

  ApplyBuoyancyToOtherLinks(_ecm);

  if (!ResolveRoverEntities(_ecm)) {
    return;
  }

  const gz::math::Pose3d pose =
    gz::sim::worldPose(roverBaseLinkEntity_, _ecm);

  if (!reportedRoverResolved_) {
    gzmsg << "WaterPhysics resolved rover ["
          << roverModelName_ << "] link ["
          << roverBaseLinkName_ << "].\n";
    reportedRoverResolved_ = true;
  }

  gz::sim::Link roverLink(roverBaseLinkEntity_);

  if (!velocityChecksEnabled_) {
    roverLink.EnableVelocityChecks(_ecm);
    velocityChecksEnabled_ = true;
  }

  const double regionFraction = WaterRegionFraction(pose);

  if (regionFraction <= 0.0) {
    submergedVolume_ = 0.0;
    submergedFrontalArea_ = 0.0;
    centerOfBuoyancy_.Set(0.0, 0.0, 0.0);
    buoyancyRamp_ = 0.0;
    return;
  }

  const gz::math::Vector3d zero;

  const auto linearVelocity = roverLink.WorldLinearVelocity(_ecm);
  const auto angularVelocity = roverLink.WorldAngularVelocity(_ecm);

  ApplyWaterForces(
    _ecm,
    pose,
    linearVelocity.value_or(zero),
    angularVelocity.value_or(zero),
    regionFraction,
    dt);
}


// ------------------------------------------------------------
// BUOYANCY FOR OTHER OBJECTS
// ------------------------------------------------------------

void WaterPhysics::RebuildOtherLinkCache(
  gz::sim::EntityComponentManager & _ecm)
{
  otherLinks_.clear();

  std::unordered_map<
    gz::sim::Entity, std::vector<gz::sim::Entity>> collisionsByLink;

  _ecm.Each<
    gz::sim::components::Collision,
    gz::sim::components::ParentEntity,
    gz::sim::components::CollisionElement>(
    [&](const gz::sim::Entity & _collision,
    const gz::sim::components::Collision *,
    const gz::sim::components::ParentEntity * _parent,
    const gz::sim::components::CollisionElement *)
    {
      collisionsByLink[_parent->Data()].push_back(_collision);
      return true;
    });

  _ecm.Each<
    gz::sim::components::Link,
    gz::sim::components::Inertial>(
    [&](const gz::sim::Entity & _link,
    const gz::sim::components::Link *,
    const gz::sim::components::Inertial *)
    {
      if (IsStaticLink(_link, _ecm) ||
      IsRoverLink(_link, _ecm, roverModelName_))
      {
        return true;
      }

      const auto it = collisionsByLink.find(_link);
      if (it == collisionsByLink.end()) {
        return true;
      }

      CachedLink cached;
      cached.link = _link;
      cached.collisions = it->second;
      otherLinks_.push_back(std::move(cached));
      return true;
    });

  for (const auto & cached : otherLinks_) {
    gz::sim::Link(cached.link).EnableVelocityChecks(_ecm);
  }
}


void WaterPhysics::ApplyBuoyancyToOtherLinks(
  gz::sim::EntityComponentManager & _ecm)
{
  for (const auto & cached : otherLinks_) {
    if (!_ecm.HasEntity(cached.link)) {
      continue;
    }

    const auto * inertial =
      _ecm.Component<gz::sim::components::Inertial>(cached.link);

    if (!inertial) {
      continue;
    }

    const auto linkPose = gz::sim::worldPose(cached.link, _ecm);

    // Wrench torques act about the centre of mass.
    const auto comWorld =
      (linkPose * inertial->Data().Pose()).Pos();

    double displacedVolume = 0.0;
    gz::math::Vector3d moment;

    for (const auto collisionEntity : cached.collisions) {
      if (!_ecm.HasEntity(collisionEntity)) {
        continue;
      }

      const auto * collision =
        _ecm.Component<gz::sim::components::CollisionElement>(
        collisionEntity);

      if (!collision || collision->Data().Geom() == nullptr) {
        continue;
      }

      const auto collisionPose =
        gz::sim::worldPose(collisionEntity, _ecm);

      bool usedMeshBounds = false;

      const auto displacement = CollisionDisplacement(
        *collision->Data().Geom(),
        collisionPose,
        waterBottomHeight_,
        waterSurfaceHeight_,
        usedMeshBounds);

      if (usedMeshBounds && !warnedMeshBounds_) {
        gzwarn << "WaterPhysics approximates mesh buoyancy "
               << "using bounding boxes.\n";
        warnedMeshBounds_ = true;
      }

      if (!displacement) {
        continue;
      }

      const double regionFraction = ComputeWaterRegionFraction(
        collisionPose.Rot(),
        collisionPose.Pos(),
        displacement->bounds,
        waterMinX_, waterMaxX_, waterMinY_, waterMaxY_);

      const double volume = displacement->volume * regionFraction;

      if (volume <= 0.0) {
        continue;
      }

      displacedVolume += volume;
      moment += displacement->center * volume;
    }

    if (displacedVolume <= 0.0) {
      continue;
    }

    const auto centerOfBuoyancy = moment / displacedVolume;

    const gz::math::Vector3d buoyancy(
      0.0, 0.0, waterDensity_ * gravity_ * displacedVolume);

    gz::sim::Link link(cached.link);

    const auto v = link.WorldLinearVelocity(_ecm)
      .value_or(gz::math::Vector3d::Zero);
    const auto w = link.WorldAngularVelocity(_ecm)
      .value_or(gz::math::Vector3d::Zero);

    // Volume-scaled damping stops floating objects bobbing forever.
    const gz::math::Vector3d force =
      buoyancy - otherLinearDamping_ * displacedVolume * v;

    const gz::math::Vector3d torque =
      (centerOfBuoyancy - comWorld).Cross(buoyancy) -
      otherAngularDamping_ * displacedVolume * w;

    link.AddWorldWrench(_ecm, force, torque);

    if (reportedGenericBuoyancy_.insert(cached.link).second) {
      const auto * name =
        _ecm.Component<gz::sim::components::Name>(cached.link);

      gzmsg << "Applying buoyancy to link ["
            << (name ? name->Data() : std::string("?"))
            << "], displaced volume [" << displacedVolume
            << " m^3], force [" << buoyancy.Z() << " N].\n";
    }
  }
}


// ------------------------------------------------------------
// FIND ROVER
// ------------------------------------------------------------

void WaterPhysics::RebuildRoverCollisionCache(
  gz::sim::EntityComponentManager & _ecm)
{
  roverCollisions_.clear();

  _ecm.Each<
    gz::sim::components::Collision,
    gz::sim::components::ParentEntity,
    gz::sim::components::CollisionElement,
    gz::sim::components::Name>(
    [&](const gz::sim::Entity & _collision,
    const gz::sim::components::Collision *,
    const gz::sim::components::ParentEntity * _parent,
    const gz::sim::components::CollisionElement *,
    const gz::sim::components::Name * _name)
    {
      if (!IsRoverLink(_parent->Data(), _ecm, roverModelName_)) {
        return true;
      }

      const auto * linkName =
      _ecm.Component<gz::sim::components::Name>(_parent->Data());

      if (!linkName ||
      linkName->Data().size() < 6 ||
      linkName->Data().compare(
        linkName->Data().size() - 6, 6, "_wheel") != 0)
      {
        return true;
      }

      for (const auto & prefix : excludedCollisionPrefixes_) {
        if (!prefix.empty() &&
        _name->Data().compare(0, prefix.size(), prefix) == 0)
        {
          return true;
        }
      }

      roverCollisions_.push_back(_collision);
      return true;
    });

  roverCollisionsCached_ = true;

  gzmsg << "WaterPhysics: " << roverCollisions_.size()
        << " rover collisions contribute to buoyancy.\n";
}


bool WaterPhysics::ResolveRoverEntities(
  gz::sim::EntityComponentManager & _ecm)
{
  const bool entitiesValid =
    _ecm.HasEntity(roverModelEntity_) &&
    _ecm.HasEntity(roverBaseLinkEntity_);

  if (entitiesValid) {
    if (!roverCollisionsCached_) {
      RebuildRoverCollisionCache(_ecm);
    }
    return true;
  }

  roverModelEntity_ = gz::sim::kNullEntity;
  roverBaseLinkEntity_ = gz::sim::kNullEntity;
  roverCollisions_.clear();
  roverCollisionsCached_ = false;
  velocityChecksEnabled_ = false;

  _ecm.Each<
    gz::sim::components::Model,
    gz::sim::components::Name>(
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
      gzmsg << "WaterPhysics waiting for rover model ["
            << roverModelName_ << "] and link ["
            << roverBaseLinkName_ << "].\n";
      warnedWaitingForRover_ = true;
    }
    return false;
  }

  warnedWaitingForRover_ = false;

  RebuildRoverCollisionCache(_ecm);

  return true;
}


// ------------------------------------------------------------
// WATER REGION (rover)
// ------------------------------------------------------------

double WaterPhysics::WaterRegionFraction(
  const gz::math::Pose3d & _pose) const
{
  // Centred on the hull so it matches the drag calculation.
  const gz::math::Vector3d hullCenterWorld =
    _pose.Pos() + _pose.Rot().RotateVector(hullCenter_);

  return ComputeWaterRegionFraction(
    _pose.Rot(),
    hullCenterWorld,
    roverDimensions_,
    waterMinX_, waterMaxX_, waterMinY_, waterMaxY_);
}


// ------------------------------------------------------------
// ROVER WATER FORCES
// ------------------------------------------------------------

void WaterPhysics::ApplyWaterForces(
  gz::sim::EntityComponentManager & _ecm,
  const gz::math::Pose3d & _pose,
  const gz::math::Vector3d & _linearVelocity,
  const gz::math::Vector3d & _angularVelocity,
  double _waterRegionFraction,
  double _dt)
{
  // The chassis collision boxes are broad collision approximations, not a
  // solid hull. Distribute the known steel volume across their envelope.
  const double bodyEnvelopeVolume =
    roverDimensions_.X() * roverDimensions_.Y() * roverDimensions_.Z();
  const gz::math::Boxd bodyEnvelope(roverDimensions_);
  const auto bodyPose =
    _pose * gz::math::Pose3d(hullCenter_, gz::math::Quaterniond());
  const auto bodyDisplacement = CalculateDisplacement(
    bodyEnvelope, bodyPose, roverDimensions_,
    waterBottomHeight_, waterSurfaceHeight_);

  gz::math::Vector3d buoyancyMoment;
  double totalSubmergedVolume = 0.0;
  bool usedMeshBounds = false;

  if (bodyDisplacement && bodyEnvelopeVolume > 0.0) {
    const double bodyVolume =
      bodyDisplacement->volume / bodyEnvelopeVolume *
      roverBodyVolume_ * _waterRegionFraction;
    totalSubmergedVolume += bodyVolume;
    buoyancyMoment += bodyDisplacement->center * bodyVolume;
  }

  // Wheel collisions are retained as individual displaced volumes.
  for (const auto collisionEntity : roverCollisions_) {
    if (!_ecm.HasEntity(collisionEntity)) {
      continue;
    }

    const auto * element =
      _ecm.Component<gz::sim::components::CollisionElement>(
      collisionEntity);

    if (!element || element->Data().Geom() == nullptr) {
      continue;
    }

    const auto collisionPose =
      gz::sim::worldPose(collisionEntity, _ecm);

    const auto displacement = CollisionDisplacement(
      *element->Data().Geom(),
      collisionPose,
      waterBottomHeight_,
      waterSurfaceHeight_,
      usedMeshBounds);

    if (!displacement) {
      continue;
    }

    const double regionFraction = ComputeWaterRegionFraction(
      collisionPose.Rot(),
      collisionPose.Pos(),
      displacement->bounds,
      waterMinX_, waterMaxX_, waterMinY_, waterMaxY_);

    const double volume = displacement->volume * regionFraction;

    if (volume <= 0.0) {
      continue;
    }

    totalSubmergedVolume += volume;
    buoyancyMoment += displacement->center * volume;
  }

  if (usedMeshBounds && !warnedMeshBounds_) {
    gzwarn << "WaterPhysics uses bounding-box approximation "
           << "for mesh collision buoyancy.\n";
    warnedMeshBounds_ = true;
  }

  submergedVolume_ = totalSubmergedVolume;

  if (totalSubmergedVolume <= 0.0) {
    submergedFrontalArea_ = 0.0;
    centerOfBuoyancy_.Set(0.0, 0.0, 0.0);
    buoyancyRamp_ = 0.0;
    return;
  }

  // Ramp buoyancy in after first contact to avoid a sudden kick.
  if (buoyancyRampTime_ > 0.0) {
    buoyancyRamp_ =
      std::min(1.0, buoyancyRamp_ + _dt / buoyancyRampTime_);
  } else {
    buoyancyRamp_ = 1.0;
  }

  const gz::math::Vector3d centerOfBuoyancyWorld =
    buoyancyMoment / totalSubmergedVolume;

  centerOfBuoyancy_ =
    _pose.Rot().RotateVectorReverse(
    centerOfBuoyancyWorld - _pose.Pos());

  const gz::math::Vector3d buoyancyForce(
    0.0, 0.0,
    buoyancyScale_ * buoyancyRamp_ *
    waterDensity_ * gravity_ * totalSubmergedVolume);

  // 2. Submerged areas for hydrodynamic drag.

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

  const double submergedBottom =
    std::max(hullBottom, waterBottomHeight_);
  const double submergedTop =
    std::min(hullTop, waterSurfaceHeight_);

  const double submergedHeight =
    std::max(0.0, submergedTop - submergedBottom);

  const double hullVerticalExtent = 2.0 * halfVerticalExtent;

  const double submergedFraction =
    hullVerticalExtent > 0.0 ?
    std::clamp(submergedHeight / hullVerticalExtent, 0.0, 1.0) : 0.0;

  const double dragDepthScale =
    submergedFraction * _waterRegionFraction;

  const double frontalAreaX =
    roverDimensions_.Y() * submergedHeight * _waterRegionFraction;

  const double frontalAreaY =
    roverDimensions_.X() * submergedHeight * _waterRegionFraction;

  const double verticalArea =
    roverDimensions_.X() * roverDimensions_.Y() *
    submergedFraction * _waterRegionFraction;

  submergedFrontalArea_ = frontalAreaX;

  // 3. Translational drag.

  const gz::math::Vector3d localVelocity =
    rotation.RotateVectorReverse(_linearVelocity);

  gz::math::Vector3d localDrag(
    -linearDragCoefficients_.X() * localVelocity.X() * dragDepthScale -
    0.5 * waterDensity_ * quadraticDragCoefficient_ * frontalAreaX *
    std::abs(localVelocity.X()) * localVelocity.X(),

    -linearDragCoefficients_.Y() * localVelocity.Y() * dragDepthScale -
    0.5 * waterDensity_ * quadraticDragCoefficient_ * frontalAreaY *
    std::abs(localVelocity.Y()) * localVelocity.Y(),

    -linearDragCoefficients_.Z() * localVelocity.Z() * dragDepthScale -
    0.5 * waterDensity_ * quadraticDragCoefficient_ * verticalArea *
    std::abs(localVelocity.Z()) * localVelocity.Z());

  // Extra heave damping proportional to displaced volume.
  localDrag.Z(
    localDrag.Z() -
    heaveVolumeDamping_ * totalSubmergedVolume * localVelocity.Z());

  const gz::math::Vector3d dragForceWorld =
    rotation.RotateVector(localDrag);

  // 4. Rotational damping.

  const gz::math::Vector3d localAngularVelocity =
    rotation.RotateVectorReverse(_angularVelocity);

  const gz::math::Vector3d localTorque(
    -rotationalDampingCoefficients_.X() *
    localAngularVelocity.X() * dragDepthScale,

    -rotationalDampingCoefficients_.Y() *
    localAngularVelocity.Y() * dragDepthScale,

    -rotationalDampingCoefficients_.Z() *
    localAngularVelocity.Z() * dragDepthScale -
    yawQuadraticDragCoefficient_ * dragDepthScale *
    std::abs(localAngularVelocity.Z()) * localAngularVelocity.Z());

  const gz::math::Vector3d torqueWorld =
    rotation.RotateVector(localTorque);

  // 5. One combined wrench, torque computed about the centre of mass.

  gz::math::Vector3d comWorld = _pose.Pos();

  if (const auto * inertial =
    _ecm.Component<gz::sim::components::Inertial>(
      roverBaseLinkEntity_))
  {
    comWorld = (_pose * inertial->Data().Pose()).Pos();
  }

  const gz::math::Vector3d buoyancyTorque =
    (centerOfBuoyancyWorld - comWorld).Cross(buoyancyForce);

  gz::sim::Link roverLink(roverBaseLinkEntity_);

  roverLink.AddWorldWrench(
    _ecm,
    buoyancyForce + dragForceWorld,
    buoyancyTorque + torqueWorld);

  if (!reportedWaterForces_) {
    gzmsg << "WaterPhysics applying forces to rover ["
          << roverModelName_ << "].\n"
          << "Effective submerged volume (steel estimate and wheels): "
          << submergedVolume_ << " m^3\n"
          << "Full-ramp buoyancy force (scaled): "
          << buoyancyScale_ * waterDensity_ * gravity_ *
      totalSubmergedVolume << " N\n"
          << "Centre of buoyancy (world): "
          << centerOfBuoyancyWorld << "\n";

    reportedWaterForces_ = true;
  }
}

}  // namespace simulation


GZ_ADD_PLUGIN(
  simulation::WaterPhysics,
  gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
  simulation::WaterPhysics,
  "simulation::WaterPhysics")
