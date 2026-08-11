#include "USVWaveBuoyancyPlugin.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <sdf/Element.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE
{
namespace systems
{
namespace
{
constexpr double kTwoPi = 6.28318530717958647692;

bool PositiveFinite(const double _value)
{
  return std::isfinite(_value) && _value > 0.0;
}

bool NonNegativeFinite(const double _value)
{
  return std::isfinite(_value) && _value >= 0.0;
}

bool FiniteVector(const math::Vector3d &_value)
{
  return std::isfinite(_value.X()) && std::isfinite(_value.Y()) &&
         std::isfinite(_value.Z());
}
}  // namespace

void USVWaveBuoyancyPlugin::Configure(
    const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm,
    EventManager &/*_eventMgr*/)
{
  this->modelEntity = _entity;
  Model model(_entity);
  if (!model.Valid(_ecm))
  {
    gzerr << "USVWaveBuoyancyPlugin must be attached to a model.\n";
    return;
  }

  if (_sdf->HasElement("link_name"))
    this->linkName = _sdf->Get<std::string>("link_name");
  if (_sdf->HasElement("sea_level"))
    this->seaLevel = _sdf->Get<double>("sea_level");
  if (_sdf->HasElement("water_density"))
    this->waterDensity = _sdf->Get<double>("water_density");
  if (_sdf->HasElement("gravity"))
    this->gravity = _sdf->Get<double>("gravity");
  if (_sdf->HasElement("total_mass"))
    this->totalMass = _sdf->Get<double>("total_mass");
  if (_sdf->HasElement("equilibrium_depth"))
    this->equilibriumDepth = _sdf->Get<double>("equilibrium_depth");
  if (_sdf->HasElement("max_submerge_depth"))
    this->maxSubmergeDepth = _sdf->Get<double>("max_submerge_depth");
  if (_sdf->HasElement("wave_ramp_time"))
    this->waveRampTime = _sdf->Get<double>("wave_ramp_time");
  if (_sdf->HasElement("linear_damping"))
    this->linearDamping = _sdf->Get<math::Vector3d>("linear_damping");
  if (_sdf->HasElement("angular_damping"))
    this->angularDamping = _sdf->Get<math::Vector3d>("angular_damping");
  if (_sdf->HasElement("enable_debug"))
    this->enableDebug = _sdf->Get<bool>("enable_debug");

  this->waves.clear();
  if (_sdf->HasElement("wave"))
  {
    // Sibling traversal needs the original parent element. Traversing a
    // cloned child only exposes the first repeated <wave> entry.
    auto sdfElem = const_cast<sdf::Element *>(_sdf.get());
    auto waveElem = sdfElem->GetElement("wave");
    while (waveElem)
    {
      Wave wave;
      if (waveElem->HasElement("amplitude"))
        wave.amplitude = waveElem->Get<double>("amplitude");
      if (waveElem->HasElement("wavelength"))
        wave.wavelength = waveElem->Get<double>("wavelength");
      if (waveElem->HasElement("speed"))
        wave.angularSpeed = waveElem->Get<double>("speed");
      if (waveElem->HasElement("direction"))
        wave.direction = waveElem->Get<math::Vector2d>("direction");

      if (!NonNegativeFinite(wave.amplitude) ||
          !PositiveFinite(wave.wavelength) ||
          !std::isfinite(wave.angularSpeed) ||
          wave.direction.Length() < 1e-9)
      {
        gzerr << "USVWaveBuoyancyPlugin received an invalid wave.\n";
        this->waves.clear();
        return;
      }
      wave.direction.Normalize();
      this->waves.push_back(wave);
      waveElem = waveElem->GetNextElement("wave");
    }
  }

  this->points.clear();
  if (_sdf->HasElement("buoyancy_point"))
  {
    auto sdfElem = const_cast<sdf::Element *>(_sdf.get());
    auto pointElem = sdfElem->GetElement("buoyancy_point");
    while (pointElem)
    {
      BuoyancyPoint point;
      if (pointElem->HasAttribute("name"))
        point.name = pointElem->GetAttribute("name")->GetAsString();
      else
        point.name = "unnamed";
      if (!pointElem->HasElement("pose"))
      {
        gzerr << "Buoyancy point [" << point.name
              << "] is missing its pose.\n";
        this->points.clear();
        return;
      }
      point.position = pointElem->Get<math::Pose3d>("pose").Pos();
      if (!FiniteVector(point.position))
      {
        gzerr << "Buoyancy point [" << point.name
              << "] has a non-finite pose.\n";
        this->points.clear();
        return;
      }
      this->points.push_back(point);
      pointElem = pointElem->GetNextElement("buoyancy_point");
    }
  }

  if (!PositiveFinite(this->waterDensity) ||
      !PositiveFinite(this->gravity) ||
      !PositiveFinite(this->totalMass) ||
      !PositiveFinite(this->equilibriumDepth) ||
      !PositiveFinite(this->maxSubmergeDepth) ||
      this->maxSubmergeDepth < this->equilibriumDepth ||
      !NonNegativeFinite(this->waveRampTime) ||
      !FiniteVector(this->linearDamping) ||
      !FiniteVector(this->angularDamping) || this->points.empty())
  {
    gzerr << "USVWaveBuoyancyPlugin configuration is invalid.\n";
    this->points.clear();
    return;
  }

  this->linkEntity = model.LinkByName(_ecm, this->linkName);
  if (this->linkEntity == kNullEntity)
  {
    gzerr << "USVWaveBuoyancyPlugin could not find link ["
          << this->linkName << "].\n";
    this->points.clear();
    return;
  }

  Link link(this->linkEntity);
  link.EnableVelocityChecks(_ecm);

  gzmsg << "USVWaveBuoyancyPlugin configured for [" << this->linkName
        << "] with " << this->points.size() << " points, "
        << this->waves.size() << " waves and total mass "
        << this->totalMass << " kg.\n";
}

double USVWaveBuoyancyPlugin::WaveHeight(
    const double _x, const double _y, const double _time) const
{
  double height = this->seaLevel;
  // Avoid an impulsive startup load when a model is spawned at the mean sea
  // level while the analytic wave at that location starts near a crest.
  const double ramp = this->waveRampTime > 0.0 ?
      std::clamp(_time / this->waveRampTime, 0.0, 1.0) : 1.0;
  for (const auto &wave : this->waves)
  {
    const double waveNumber = kTwoPi / wave.wavelength;
    const double projectedPosition =
        wave.direction.X() * _x + wave.direction.Y() * _y;
    height += ramp * wave.amplitude * std::sin(
        waveNumber * projectedPosition - wave.angularSpeed * _time);
  }
  return height;
}

void USVWaveBuoyancyPlugin::PreUpdate(
    const UpdateInfo &_info, EntityComponentManager &_ecm)
{
  if (_info.paused || this->linkEntity == kNullEntity || this->points.empty())
    return;

  Link link(this->linkEntity);
  const auto pose = link.WorldPose(_ecm);
  const auto linearVelocity = link.WorldLinearVelocity(_ecm);
  const auto angularVelocity = link.WorldAngularVelocity(_ecm);
  if (!pose || !linearVelocity || !angularVelocity)
    return;

  const double time =
      std::chrono::duration<double>(_info.simTime).count();
  if (this->waveStartTime < 0.0 || time < this->waveStartTime)
    this->waveStartTime = time;
  const double waveTime = time - this->waveStartTime;
  const double pointArea = this->totalMass /
      (this->waterDensity * static_cast<double>(this->points.size()) *
       this->equilibriumDepth);
  const double maxPointForce = this->waterDensity * this->gravity *
      pointArea * this->maxSubmergeDepth;

  // The legacy visual-following model intentionally disabled native gravity
  // on all of its fixed child links. Apply the configured whole-model weight
  // here so that force-based buoyancy is deterministic and a dry hull always
  // falls back toward the water instead of coasting upward indefinitely.
  link.AddWorldForce(
      _ecm, math::Vector3d(0.0, 0.0, -this->totalMass * this->gravity));

  double wetness = 0.0;
  double totalBuoyancy = 0.0;
  for (const auto &point : this->points)
  {
    const math::Vector3d worldPoint =
        pose->Pos() + pose->Rot().RotateVector(point.position);
    const double waterHeight = this->WaveHeight(
        worldPoint.X(), worldPoint.Y(), waveTime);
    const double depth = std::clamp(
        waterHeight - worldPoint.Z(), 0.0, this->maxSubmergeDepth);
    if (depth <= 0.0)
      continue;

    const double forceMagnitude = std::min(
        this->waterDensity * this->gravity * pointArea * depth,
        maxPointForce);
    link.AddWorldForce(
        _ecm, math::Vector3d(0.0, 0.0, forceMagnitude), point.position);
    totalBuoyancy += forceMagnitude;
    wetness += std::clamp(depth / this->equilibriumDepth, 0.0, 1.0);
  }

  wetness /= static_cast<double>(this->points.size());
  if (wetness > 0.0)
  {
    const math::Vector3d bodyVelocity =
        pose->Rot().RotateVectorReverse(*linearVelocity);
    const math::Vector3d bodyAngularVelocity =
        pose->Rot().RotateVectorReverse(*angularVelocity);
    const math::Vector3d bodyDampingForce(
        -this->linearDamping.X() * bodyVelocity.X() * wetness,
        -this->linearDamping.Y() * bodyVelocity.Y() * wetness,
        -this->linearDamping.Z() * bodyVelocity.Z() * wetness);
    const math::Vector3d bodyDampingTorque(
        -this->angularDamping.X() * bodyAngularVelocity.X() * wetness,
        -this->angularDamping.Y() * bodyAngularVelocity.Y() * wetness,
        -this->angularDamping.Z() * bodyAngularVelocity.Z() * wetness);
    link.AddWorldWrench(
        _ecm,
        pose->Rot().RotateVector(bodyDampingForce),
        pose->Rot().RotateVector(bodyDampingTorque));
  }

  if (this->enableDebug && _info.iterations % 250u == 0u)
  {
    gzmsg << "USV buoyancy: z=" << pose->Pos().Z()
          << " force=" << totalBuoyancy
          << " wetness=" << wetness << "\n";
  }
}

}  // namespace systems
}  // namespace GZ_SIM_VERSION_NAMESPACE
}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(gz::sim::systems::USVWaveBuoyancyPlugin,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::USVWaveBuoyancyPlugin,
                    "gz::sim::systems::USVWaveBuoyancyPlugin")
