#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/PoseCmd.hh>

#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/transport/Node.hh>

namespace abbsort
{
namespace systems
{
class ConveyorSystem
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  struct ParcelInfo
  {
    gz::sim::Entity modelEntity{gz::sim::kNullEntity};
    gz::sim::Entity linkEntity{gz::sim::kNullEntity};
    std::string name;
    double mass{1.0};
  };

public:
  void Configure(
    const gz::sim::Entity &,
    const std::shared_ptr<const sdf::Element> &_sdf,
    gz::sim::EntityComponentManager &,
    gz::sim::EventManager &) override
  {
    auto getDouble = [&](const std::string &_key, double _def) {
      return _sdf && _sdf->HasElement(_key) ? _sdf->Get<double>(_key) : _def;
    };
    auto getString = [&](const std::string &_key, const std::string &_def) {
      return _sdf && _sdf->HasElement(_key) ? _sdf->Get<std::string>(_key) : _def;
    };
    auto getBool = [&](const std::string &_key, bool _def) {
      return _sdf && _sdf->HasElement(_key) ? _sdf->Get<bool>(_key) : _def;
    };

    pickX_ = getDouble("pick_x", 0.0);
    mainSpeed_ = getDouble("main_speed", 0.45);
    regionalSpeed_ = getDouble("regional_speed", 0.20);
    frictionAccel_ = getDouble("friction_accel", 5.88);
    servoTau_ = std::max(0.005, getDouble("servo_tau", 0.05));
    maxAccel_ = std::max(0.5, getDouble("max_accel", 15.0));
    mainXMin_ = getDouble("main_x_min", -2.55);
    mainXMax_ = getDouble("main_x_max", 1.15);
    mainYMin_ = getDouble("main_y_min", 0.15);
    mainYMax_ = getDouble("main_y_max", 0.70);
    regionalYMin_ = getDouble("regional_y_min", 0.70);
    regionalYMax_ = getDouble("regional_y_max", 2.62);
    regionalStopY_ = getDouble("regional_stop_y", 2.60);
    laneHalfWidth_ = getDouble("lane_half_width", 0.085);
    parcelPrefix_ = getString("parcel_prefix", "parcel_");
    robotModel_ = getString("robot_model", "abb_irb1200");
    verbose_ = getBool("verbose", true);

    std::string lanesStr = getString(
      "lane_xs", "-0.285 -0.115 0.065 0.235 0.415 0.585");
    std::istringstream iss(lanesStr);
    double laneX = 0.0;
    while (iss >> laneX)
    {
      lanes_.push_back(laneX);
    }
    if (lanes_.empty())
    {
      lanes_ = {-0.285, -0.115, 0.065, 0.235, 0.415, 0.585};
    }

    attachSub_ = node_.Subscribe(
      "/gripper/attach", &ConveyorSystem::OnAttach, this);
    detachSub_ = node_.Subscribe(
      "/gripper/detach", &ConveyorSystem::OnDetach, this);

    ignmsg << "[ConveyorSystem] ready: pick_x=" << pickX_
           << " main_speed=" << mainSpeed_
           << " regional_speed=" << regionalSpeed_
           << " lanes=" << lanes_.size() << std::endl;
  }

  void PreUpdate(
    const gz::sim::UpdateInfo &_info,
    gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused)
    {
      return;
    }

    std::string attached;
    std::string pendingDetach;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      attached = attachedModel_;
      if (!pendingDetach_.empty())
      {
        pendingDetach = pendingDetach_;
        pendingDetach_.clear();
      }
    }

    RefreshParcels(_ecm);

    if (!pendingDetach.empty())
    {
      auto it = parcels_.find(pendingDetach);
      if (it != parcels_.end())
      {
        _ecm.RemoveComponent<gz::sim::components::WorldPoseCmd>(
          it->second.modelEntity);
        _ecm.RemoveComponent<gz::sim::components::LinearVelocityCmd>(
          it->second.linkEntity);
        _ecm.RemoveComponent<gz::sim::components::WorldLinearVelocityCmd>(
          it->second.linkEntity);
        _ecm.RemoveComponent<gz::sim::components::AngularVelocityCmd>(
          it->second.linkEntity);
        _ecm.RemoveComponent<gz::sim::components::WorldAngularVelocityCmd>(
          it->second.linkEntity);
      }
    }

    if (!attached.empty())
    {
      HoldAttached(_ecm, attached);
    }

    DriveConveyors(_ecm, attached);

    if (verbose_)
    {
      const double now = std::chrono::duration<double>(_info.simTime).count();
      if (now - lastLogTime_ >= 1.0)
      {
        lastLogTime_ = now;
        LogStatus(_ecm, attached, now);
      }
    }
  }

private:
  void OnAttach(const ignition::msgs::StringMsg &_msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    attachedModel_ = _msg.data();
    pendingDetach_.clear();
    ignmsg << "[ConveyorSystem] attach -> " << attachedModel_ << std::endl;
  }

  void OnDetach(const ignition::msgs::StringMsg &_msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (attachedModel_ == _msg.data())
    {
      attachedModel_.clear();
      pendingDetach_ = _msg.data();
      ignmsg << "[ConveyorSystem] detach -> " << _msg.data() << std::endl;
    }
  }

  void RefreshParcels(gz::sim::EntityComponentManager &_ecm)
  {
    std::vector<std::pair<std::string, gz::sim::Entity>> discovered;
    _ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
      [&](const gz::sim::Entity &_entity,
          const gz::sim::components::Model *,
          const gz::sim::components::Name *_name) -> bool
      {
        if (_name->Data().rfind(parcelPrefix_, 0) == 0)
        {
          discovered.emplace_back(_name->Data(), _entity);
        }
        return true;
      });

    std::unordered_map<std::string, ParcelInfo> found;
    for (const auto &entry : discovered)
    {
      const std::string &name = entry.first;
      const gz::sim::Entity modelEntity = entry.second;
      gz::sim::Model model(modelEntity);
      const gz::sim::Entity linkEntity = model.CanonicalLink(_ecm);
      if (linkEntity == gz::sim::kNullEntity)
      {
        continue;
      }

      ParcelInfo info;
      info.modelEntity = modelEntity;
      info.linkEntity = linkEntity;
      info.name = name;

      auto it = parcels_.find(name);
      if (it != parcels_.end() &&
          it->second.modelEntity == modelEntity &&
          it->second.linkEntity == linkEntity)
      {
        info = it->second;
      }
      else
      {
        gz::sim::Link link(linkEntity);
        link.EnableVelocityChecks(_ecm, true);
      }

      auto *inertial = _ecm.Component<gz::sim::components::Inertial>(linkEntity);
      if (inertial != nullptr)
      {
        info.mass = std::max(0.01, inertial->Data().MassMatrix().Mass());
      }
      found[name] = info;
    }
    parcels_.swap(found);
  }

  bool ResolveTcpLinks(gz::sim::EntityComponentManager &_ecm)
  {
    if (leftFinger_ != gz::sim::kNullEntity &&
        rightFinger_ != gz::sim::kNullEntity)
    {
      return true;
    }

    leftFinger_ = gz::sim::kNullEntity;
    rightFinger_ = gz::sim::kNullEntity;
    const gz::sim::Entity robot = _ecm.EntityByComponents(
      gz::sim::components::Model(),
      gz::sim::components::Name(robotModel_));
    if (robot == gz::sim::kNullEntity)
    {
      ignwarn << "[ConveyorSystem] robot model not found: " << robotModel_
              << std::endl;
      return false;
    }
    gz::sim::Model robotModel(robot);
    leftFinger_ = robotModel.LinkByName(_ecm, "gripper_left_finger");
    rightFinger_ = robotModel.LinkByName(_ecm, "gripper_right_finger");
    if (leftFinger_ == gz::sim::kNullEntity ||
        rightFinger_ == gz::sim::kNullEntity)
    {
      ignwarn << "[ConveyorSystem] finger links not found: left="
              << leftFinger_ << " right=" << rightFinger_ << std::endl;
    }
    return leftFinger_ != gz::sim::kNullEntity &&
           rightFinger_ != gz::sim::kNullEntity;
  }

  void HoldAttached(
    gz::sim::EntityComponentManager &_ecm, const std::string &_modelName)
  {
    auto it = parcels_.find(_modelName);
    if (it == parcels_.end())
    {
      return;
    }
    if (!ResolveTcpLinks(_ecm))
    {
      return;
    }

    // gripper_tcp is the midpoint between the two symmetric finger links,
    // with the same orientation as the finger links.
    const gz::math::Pose3d leftPose = gz::sim::worldPose(leftFinger_, _ecm);
    const gz::math::Pose3d rightPose = gz::sim::worldPose(rightFinger_, _ecm);
    const gz::math::Vector3d tcpPos =
      (leftPose.Pos() + rightPose.Pos()) * 0.5;
    const gz::math::Pose3d tcpPose(tcpPos, leftPose.Rot());

    gz::sim::Model parcel(it->second.modelEntity);
    parcel.SetWorldPoseCmd(_ecm, tcpPose);

    gz::sim::Link link(it->second.linkEntity);
    link.SetLinearVelocity(_ecm, gz::math::Vector3d::Zero);
    link.SetAngularVelocity(_ecm, gz::math::Vector3d::Zero);
  }

  void DriveLink(
    gz::sim::EntityComponentManager &_ecm,
    const ParcelInfo &_parcel,
    const gz::math::Vector3d &_dir,
    double _vTarget,
    double _vCurrent,
    double _accelLimit)
  {
    const double aDes = std::clamp(
      (_vTarget - _vCurrent) / servoTau_, -_accelLimit, _accelLimit);
    double aFF = 0.0;
    if (std::fabs(_vTarget) > 0.005)
    {
      aFF = std::copysign(frictionAccel_, _vTarget);
    }
    else if (std::fabs(_vCurrent) < 0.01)
    {
      return;
    }
    const double maxTotal = _accelLimit + frictionAccel_;
    const double aTotal = std::clamp(aDes + aFF, -maxTotal, maxTotal);
    gz::sim::Link(_parcel.linkEntity).AddWorldForce(
      _ecm, _dir * (_parcel.mass * aTotal));
  }

  void DriveConveyors(
    gz::sim::EntityComponentManager &_ecm, const std::string &_attached)
  {
    struct MainItem
    {
      ParcelInfo info;
      double x;
      double y;
      double vx;
    };
    struct RegionItem
    {
      ParcelInfo info;
      double x;
      double y;
      double vx;
      double vy;
      size_t lane;
    };
    std::vector<MainItem> mainItems;
    std::vector<RegionItem> regionItems;

    for (const auto &entry : parcels_)
    {
      const ParcelInfo &parcel = entry.second;
      if (parcel.name == _attached)
      {
        continue;
      }
      auto *poseComp =
        _ecm.Component<gz::sim::components::WorldPose>(parcel.modelEntity);
      if (poseComp == nullptr)
      {
        poseComp = _ecm.Component<gz::sim::components::WorldPose>(
          parcel.linkEntity);
      }
      if (poseComp == nullptr)
      {
        continue;
      }
      const auto &pos = poseComp->Data().Pos();
      if (pos.Z() < 0.50 || pos.Z() > 0.86)
      {
        continue;
      }

      gz::sim::Link link(parcel.linkEntity);
      auto velOpt = link.WorldLinearVelocity(_ecm);
      const gz::math::Vector3d vel =
        velOpt.value_or(gz::math::Vector3d::Zero);

      if (pos.X() >= mainXMin_ && pos.X() <= mainXMax_ &&
          pos.Y() >= mainYMin_ && pos.Y() <= mainYMax_)
      {
        mainItems.push_back({parcel, pos.X(), pos.Y(), vel.X()});
      }
      else if (pos.Y() >= regionalYMin_ && pos.Y() <= regionalYMax_)
      {
        size_t bestLane = 0;
        double bestDist = 1e9;
        for (size_t i = 0; i < lanes_.size(); ++i)
        {
          const double dist = std::fabs(pos.X() - lanes_[i]);
          if (dist < bestDist)
          {
            bestDist = dist;
            bestLane = i;
          }
        }
        if (bestDist <= laneHalfWidth_ + 0.03)
        {
          regionItems.push_back(
            {parcel, pos.X(), pos.Y(), vel.X(), vel.Y(), bestLane});
        }
      }
    }

    if (!mainItems.empty())
    {
      auto frontIt = std::max_element(
        mainItems.begin(), mainItems.end(),
        [](const MainItem &_a, const MainItem &_b) { return _a.x < _b.x; });
      // 夹取/搬运期间主传送带暂停，避免后续包裹追尾正在被夹起的包裹
      const bool grasped = !_attached.empty();
      const bool holding = frontIt->x >= pickX_ - 0.05;

      for (const auto &item : mainItems)
      {
        double vTarget = 0.0;
        if (!grasped && !holding)
        {
          vTarget = mainSpeed_;
        }
        else if (!grasped && holding && item.info.name == frontIt->info.name)
        {
          const double err = pickX_ - item.x;
          if (std::fabs(err) < 0.002 && std::fabs(item.vx) < 0.01)
          {
            continue;
          }
          vTarget = std::clamp(2.5 * err, -0.15, 0.15);
        }
        DriveLink(
          _ecm, item.info, gz::math::Vector3d::UnitX, vTarget, item.vx,
          maxAccel_);
      }
    }

    for (const auto &item : regionItems)
    {
      const double vTarget = item.y < regionalStopY_ ? regionalSpeed_ : 0.0;
      DriveLink(
        _ecm, item.info, gz::math::Vector3d::UnitY, vTarget, item.vy,
        maxAccel_);

      const double laneX = lanes_[item.lane];
      const double xErr = laneX - item.x;
      if (std::fabs(xErr) > 0.006)
      {
        const double vxTarget = std::clamp(1.5 * xErr, -0.08, 0.08);
        const double aDes = std::clamp(
          (vxTarget - item.vx) / servoTau_, -maxAccel_, maxAccel_);
        const double aFF = std::copysign(frictionAccel_, xErr);
        const double maxTotal = maxAccel_ + frictionAccel_;
        const double ax = std::clamp(aDes + aFF, -maxTotal, maxTotal);
        gz::sim::Link(item.info.linkEntity).AddWorldForce(
          _ecm, gz::math::Vector3d(ax * item.info.mass, 0.0, 0.0));
      }
    }
  }

  void LogStatus(
    gz::sim::EntityComponentManager &_ecm,
    const std::string &_attached,
    double _now)
  {
    std::ostringstream out;
    out << "[ConveyorSystem t=" << _now << " n=" << parcels_.size() << "]";
    for (const auto &entry : parcels_)
    {
      const ParcelInfo &parcel = entry.second;
      auto *poseComp =
        _ecm.Component<gz::sim::components::WorldPose>(parcel.modelEntity);
      if (poseComp == nullptr)
      {
        poseComp = _ecm.Component<gz::sim::components::WorldPose>(
          parcel.linkEntity);
      }
      if (poseComp == nullptr)
      {
        out << " " << parcel.name << "(nopose)";
        continue;
      }
      const auto &pos = poseComp->Data().Pos();
      gz::sim::Link link(parcel.linkEntity);
      auto velOpt = link.WorldLinearVelocity(_ecm);
      const gz::math::Vector3d vel =
        velOpt.value_or(gz::math::Vector3d::Zero);
      out << " " << parcel.name << "("
          << pos.X() << "," << pos.Y() << "," << pos.Z()
          << ";v=" << vel.X() << "," << vel.Y() << "," << vel.Z() << ")";
    }
    if (!_attached.empty())
    {
      out << " [attached=" << _attached << "]";
    }
    ignmsg << out.str() << std::endl;
  }

  double pickX_{0.0};
  double mainSpeed_{0.45};
  double regionalSpeed_{0.20};
  double frictionAccel_{5.88};
  double servoTau_{0.05};
  double maxAccel_{15.0};
  double mainXMin_{-2.55};
  double mainXMax_{1.15};
  double mainYMin_{0.15};
  double mainYMax_{0.70};
  double regionalYMin_{0.70};
  double regionalYMax_{2.62};
  double regionalStopY_{2.60};
  double laneHalfWidth_{0.085};
  std::string parcelPrefix_{"parcel_"};
  std::string robotModel_{"abb_irb1200"};
  bool verbose_{true};
  std::vector<double> lanes_;
  std::unordered_map<std::string, ParcelInfo> parcels_;
  gz::sim::Entity leftFinger_{gz::sim::kNullEntity};
  gz::sim::Entity rightFinger_{gz::sim::kNullEntity};
  ignition::transport::Node node_;
  bool attachSub_{false};
  bool detachSub_{false};
  std::mutex mutex_;
  std::string attachedModel_;
  std::string pendingDetach_;
  double lastLogTime_{-1.0};
};
}
}

IGNITION_ADD_PLUGIN(
  abbsort::systems::ConveyorSystem,
  gz::sim::System,
  abbsort::systems::ConveyorSystem::ISystemConfigure,
  abbsort::systems::ConveyorSystem::ISystemPreUpdate)
