#ifndef UAV_USV_GAZEBO_USV_WAVE_BUOYANCY_PLUGIN_HPP_
#define UAV_USV_GAZEBO_USV_WAVE_BUOYANCY_PLUGIN_HPP_

#include <memory>
#include <string>
#include <vector>

#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE
{
namespace systems
{

/// Multi-point, force-based buoyancy for the USV-M1500 catamaran.
///
/// The plugin samples a small analytic wave field at each configured point,
/// applies hydrostatic forces at those points, and adds body-frame water
/// damping. It never writes model pose commands and does not require a water
/// collision mesh.
class USVWaveBuoyancyPlugin final
    : public System,
      public ISystemConfigure,
      public ISystemPreUpdate
{
  public: void Configure(
      const Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      EntityComponentManager &_ecm,
      EventManager &_eventMgr) override;

  public: void PreUpdate(
      const UpdateInfo &_info,
      EntityComponentManager &_ecm) override;

  private: struct Wave
  {
    double amplitude{0.0};
    double wavelength{1.0};
    double angularSpeed{0.0};
    math::Vector2d direction{1.0, 0.0};
  };

  private: struct BuoyancyPoint
  {
    std::string name;
    math::Vector3d position{0.0, 0.0, 0.0};
  };

  private: double WaveHeight(double _x, double _y, double _time) const;

  private: Entity modelEntity{kNullEntity};
  private: Entity linkEntity{kNullEntity};
  private: std::string linkName{"base_link"};
  private: double seaLevel{0.0};
  private: double waterDensity{1000.0};
  private: double gravity{9.8};
  private: double totalMass{35.0};
  private: double equilibriumDepth{0.10};
  private: double maxSubmergeDepth{0.25};
  private: double waveRampTime{8.0};
  private: double waveStartTime{-1.0};
  private: math::Vector3d linearDamping{20.0, 50.0, 300.0};
  private: math::Vector3d angularDamping{100.0, 100.0, 15.0};
  private: bool enableDebug{false};
  private: std::vector<Wave> waves;
  private: std::vector<BuoyancyPoint> points;
};

}  // namespace systems
}  // namespace GZ_SIM_VERSION_NAMESPACE
}  // namespace sim
}  // namespace gz

#endif  // UAV_USV_GAZEBO_USV_WAVE_BUOYANCY_PLUGIN_HPP_
