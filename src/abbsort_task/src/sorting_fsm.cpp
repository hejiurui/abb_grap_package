#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <abbsort_msgs/msg/detected_parcel.hpp>
#include <abbsort_msgs/msg/weight_result.hpp>

#include <ignition/msgs/pose_v.pb.h>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/transport/Node.hh>

namespace mgi = moveit::planning_interface;

static const double kDegToRad = M_PI / 180.0;

struct Vec3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct ParcelResult
{
  std::string parcel;
  std::string region;
  std::string code;
  std::string color;
  std::string weight_class;
  double mass_kg{0.0};
  double lane_x{0.0};
};

struct RegionResult
{
  std::string region;
  std::string code;
  std::string color;
  double x{0.0};
  double y{0.0};
  float confidence{0.0f};
};

class SortingFsm : public rclcpp::Node
{
public:
  explicit SortingFsm(const rclcpp::NodeOptions & options)
  : Node("sorting_fsm", options)
  {
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<double>("robot_base_x", 0.15);
    declare_parameter<double>("robot_base_y", 0.05);
    declare_parameter<double>("robot_base_z", 0.45);
    declare_parameter<double>("pick_x", 0.0);
    declare_parameter<double>("pick_y", 0.48);
    declare_parameter<double>("pick_z", 0.64);
    declare_parameter<double>("approach_z", 0.83);
    declare_parameter<std::vector<std::string>>(
      "parcel_order",
      {"parcel_sd_light", "parcel_sd_heavy",
        "parcel_hb_light", "parcel_hb_heavy",
        "parcel_hn_light", "parcel_hn_heavy"});
    declare_parameter<double>("chute_x_sd", -0.20);
    declare_parameter<double>("chute_x_hb", 0.15);
    declare_parameter<double>("chute_x_hn", 0.50);
    declare_parameter<double>("lane_offset", 0.085);
    declare_parameter<double>("chute_y", 0.76);
    declare_parameter<double>("chute_z", 0.68);
    declare_parameter<double>("chute_approach_z", 0.76);
    declare_parameter<double>("gripper_open", 0.0);
    declare_parameter<double>("gripper_close", 0.04);
    declare_parameter<double>("convey_timeout", 60.0);
    declare_parameter<double>("weight_timeout", 20.0);
    declare_parameter<double>("region_timeout", 10.0);
    declare_parameter<int>("region_confirm_count", 2);
    declare_parameter<double>("outfeed_timeout", 40.0);
    declare_parameter<double>("outfeed_y_min", 2.50);
    declare_parameter<double>("home_j2", -30.0);
    declare_parameter<double>("home_j3", 45.0);
    declare_parameter<double>("home_j5", -60.0);
    base_frame_ = get_parameter("base_frame").as_string();

    state_pub_ = create_publisher<std_msgs::msg::String>("/sorting/state", 10);
    gripper_cmd_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/gripper_controller/joint_trajectory", 10);
    weight_sub_ = create_subscription<abbsort_msgs::msg::WeightResult>(
      "/sorting/weight", 50,
      [this](const abbsort_msgs::msg::WeightResult::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::string key =
          msg->parcel_id.empty() ? msg->region_id : msg->parcel_id;
        weight_class_by_parcel_[key] = msg->weight_class;
        weight_mass_by_parcel_[key] = msg->mass_kg;
      });
    region_sub_ = create_subscription<abbsort_msgs::msg::DetectedParcel>(
      "/sorting/region", 50,
      [this](const abbsort_msgs::msg::DetectedParcel::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++region_seq_;
        last_region_ = msg->region_id;
        last_region_code_ = msg->code_id;
        last_region_color_ = msg->color_id;
        last_region_x_ = msg->position.x;
        last_region_y_ = msg->position.y;
        last_region_conf_ = msg->confidence;
      });

    gz_node_ = std::make_shared<ignition::transport::Node>();
    gz_node_->Subscribe(
      "/world/abbsort_world/pose/info", &SortingFsm::onGzPose, this);
    attach_pub_ = gz_node_->Advertise<ignition::msgs::StringMsg>(
      "/gripper/attach");
    detach_pub_ = gz_node_->Advertise<ignition::msgs::StringMsg>(
      "/gripper/detach");

    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "/sorting/start",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = true;
        response->message = "Sorting cycle started";
        start_requested_ = true;
      });
    RCLCPP_INFO(get_logger(), "sorting_fsm ready. Call /sorting/start to begin.");
  }

  void run()
  {
    auto node = shared_from_this();
    arm_ = std::make_unique<mgi::MoveGroupInterface>(node, "manipulator");
    arm_->setPoseReferenceFrame(base_frame_);
    arm_->setEndEffectorLink("gripper_tcp");
    arm_->setPlanningPipelineId("pilz_industrial_motion_planner");
    arm_->setPlannerId("PTP");
    arm_->setPlanningTime(3.0);
    arm_->setNumPlanningAttempts(3);
    arm_->setGoalPositionTolerance(0.005);
    arm_->setGoalOrientationTolerance(0.05);
    arm_->setMaxVelocityScalingFactor(0.3);
    arm_->setMaxAccelerationScalingFactor(0.15);

    while (rclcpp::ok() && !start_requested_)
    {
      rclcpp::sleep_for(std::chrono::milliseconds(200));
    }
    if (!rclcpp::ok())
    {
      return;
    }

    RCLCPP_INFO(get_logger(), "Start received. Beginning 6-parcel sorting cycle.");
    publishState("INIT");
    if (!moveHome())
    {
      publishState("FAULT");
      rclcpp::sleep_for(std::chrono::milliseconds(500));
      rclcpp::shutdown();
      return;
    }
    openGripper();

    const auto order = get_parameter("parcel_order").as_string_array();
    if (order.empty())
    {
      RCLCPP_ERROR(get_logger(), "parcel_order is empty");
      publishState("FAULT");
      rclcpp::shutdown();
      return;
    }

    results_.clear();
    bool ok = true;
    for (size_t i = 0; i < order.size() && rclcpp::ok(); ++i)
    {
      if (!executeParcelCycle(order[i], static_cast<int>(i) + 1,
          static_cast<int>(order.size())))
      {
        ok = false;
        break;
      }
    }

    if (ok && rclcpp::ok())
    {
      publishState("OUTFEED");
      ok = waitForOutfeed(order);
    }

    logSummary();
    publishState(ok ? "COMPLETE" : "FAULT");
    rclcpp::sleep_for(std::chrono::milliseconds(500));
    rclcpp::shutdown();
  }

private:
  void onGzPose(const ignition::msgs::Pose_V &_msg)
  {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    for (int i = 0; i < _msg.pose_size(); ++i)
    {
      const auto &pose = _msg.pose(i);
      poses_[pose.name()] = Vec3{
        pose.position().x(), pose.position().y(), pose.position().z()};
    }
  }

  bool getPose(const std::string &_name, Vec3 &_out)
  {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    auto it = poses_.find(_name);
    if (it == poses_.end())
    {
      return false;
    }
    _out = it->second;
    return true;
  }

  std::string chuteXFor(const std::string &_region) const
  {
    if (_region == "山东") return "chute_x_sd";
    if (_region == "河北") return "chute_x_hb";
    if (_region == "河南") return "chute_x_hn";
    return "chute_x_hb";
  }

  bool executeParcelCycle(
    const std::string &_parcel, int _index, int _total)
  {
    const double base_x = get_parameter("robot_base_x").as_double();
    const double base_y = get_parameter("robot_base_y").as_double();
    const double base_z = get_parameter("robot_base_z").as_double();
    const double pick_x_world = get_parameter("pick_x").as_double();
    const double pick_x = pick_x_world - base_x;
    const double pick_y = get_parameter("pick_y").as_double() - base_y;
    const double pick_z = get_parameter("pick_z").as_double() - base_z;
    const double approach_z = get_parameter("approach_z").as_double() - base_z;
    const double chute_y = get_parameter("chute_y").as_double() - base_y;
    const double chute_z = get_parameter("chute_z").as_double() - base_z;
    const double chute_approach_z =
      get_parameter("chute_approach_z").as_double() - base_z;
    const double lane_offset = get_parameter("lane_offset").as_double();

    RCLCPP_INFO(
      get_logger(), "===== Parcel %d/%d: %s =====",
      _index, _total, _parcel.c_str());

    publishState("CONVEYING");
    if (!waitForParcelAtPick(_parcel, pick_x_world))
    {
      return false;
    }

    publishState("WEIGHING");
    const std::string weight_class = waitForWeight(_parcel);
    if (weight_class.empty())
    {
      RCLCPP_ERROR(
        get_logger(), "No weight result for parcel %s", _parcel.c_str());
      return false;
    }
    double mass_kg = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      mass_kg = weight_mass_by_parcel_[_parcel];
    }

    publishState("IDENTIFYING");
    const RegionResult region_result = waitForRegion(_parcel);
    if (region_result.region.empty())
    {
      return false;
    }
    const std::string & region = region_result.region;

    const bool heavy = weight_class == "重物";
    const double chute_x_world =
      get_parameter(chuteXFor(region)).as_double() +
      (heavy ? lane_offset : -lane_offset);
    const double chute_x = chute_x_world - base_x;
    RCLCPP_INFO(
      get_logger(),
      "分拣判定: parcel=%s 颜色=%s色(%s) -> %s | 称重=%.2f kg -> %s | 目标通道 x=%.3f m",
      _parcel.c_str(), region_result.color.c_str(), region_result.code.c_str(),
      region.c_str(), mass_kg, weight_class.c_str(), chute_x_world);

    publishState("PICK_APPROACH");
    geometry_msgs::msg::Pose above = makeTopDownPose(pick_x, pick_y, approach_z);
    if (!moveToPose(above, "pick_approach"))
    {
      return false;
    }

    publishState("PICKING");
    geometry_msgs::msg::Pose pick = makeTopDownPose(pick_x, pick_y, pick_z);
    if (!moveToPose(pick, "pick"))
    {
      return false;
    }
    closeGripper();
    attachParcel(_parcel);
    rclcpp::sleep_for(std::chrono::milliseconds(300));

    publishState("LIFTING");
    if (!moveToPose(above, "lift"))
    {
      return false;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(800));

    publishState("TRANSFER");
    geometry_msgs::msg::Pose chute_above =
      makeTopDownPose(chute_x, chute_y, chute_approach_z);
    if (!moveToPose(chute_above, "transfer"))
    {
      return false;
    }

    publishState("RELEASING");
    geometry_msgs::msg::Pose drop =
      makeTopDownPose(chute_x, chute_y, chute_z);
    if (!moveToPose(drop, "drop"))
    {
      return false;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(200));
    openGripper();
    rclcpp::sleep_for(std::chrono::milliseconds(300));
    detachParcel(_parcel);
    rclcpp::sleep_for(std::chrono::milliseconds(300));
    geometry_msgs::msg::Pose lift_out =
      makeTopDownPose(chute_x, chute_y, chute_approach_z);
    if (!moveToPose(lift_out, "lift_out"))
    {
      return false;
    }

    publishState("RESET");
    if (!moveHome())
    {
      return false;
    }

    results_.push_back(ParcelResult{
      _parcel, region, region_result.code, region_result.color,
      weight_class, mass_kg, chute_x_world});
    return true;
  }

  bool waitForParcelAtPick(const std::string &_parcel, double _pick_x)
  {
    const auto timeout =
      std::chrono::duration<double>(get_parameter("convey_timeout").as_double());
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    Vec3 pose;
    bool logged = false;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    {
      if (getPose(_parcel, pose))
      {
        const bool at_pick =
          std::fabs(pose.x - _pick_x) < 0.035 &&
          std::fabs(pose.y - 0.48) < 0.08 &&
          pose.z > 0.55 && pose.z < 0.75;
        if (at_pick && !logged)
        {
          RCLCPP_INFO(
            get_logger(), "主传送带: %s 已到达取件点 (x=%.3f, y=%.3f, z=%.3f)",
            _parcel.c_str(), pose.x, pose.y, pose.z);
          logged = true;
        }
        if (at_pick)
        {
          return true;
        }
      }
      rclcpp::sleep_for(std::chrono::milliseconds(50));
    }
    RCLCPP_ERROR(
      get_logger(), "Timeout waiting for %s at pick point (last x=%.3f y=%.3f z=%.3f)",
      _parcel.c_str(), pose.x, pose.y, pose.z);
    return false;
  }

  std::string waitForWeight(const std::string &_parcel)
  {
    const auto timeout =
      std::chrono::duration<double>(get_parameter("weight_timeout").as_double());
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = weight_class_by_parcel_.find(_parcel);
        if (it != weight_class_by_parcel_.end())
        {
          RCLCPP_INFO(
            get_logger(), "模拟称重: parcel=%s mass=%.2f kg -> %s",
            _parcel.c_str(), weight_mass_by_parcel_[_parcel], it->second.c_str());
          return it->second;
        }
      }
      rclcpp::sleep_for(std::chrono::milliseconds(50));
    }
    return "";
  }

  RegionResult waitForRegion(const std::string &_parcel)
  {
    const auto timeout =
      std::chrono::duration<double>(get_parameter("region_timeout").as_double());
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    const int confirm_count =
      std::max(1, static_cast<int>(get_parameter("region_confirm_count").as_int()));

    uint64_t start_seq = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      start_seq = region_seq_;
    }

    uint64_t last_seq = start_seq;
    std::string candidate;
    int count = 0;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    {
      RegionResult current;
      uint64_t seq = 0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        seq = region_seq_;
        if (seq > start_seq && seq != last_seq)
        {
          current.region = last_region_;
          current.code = last_region_code_;
          current.color = last_region_color_;
          current.x = last_region_x_;
          current.y = last_region_y_;
          current.confidence = last_region_conf_;
        }
      }
      if (!current.region.empty())
      {
        last_seq = seq;
        if (current.region == candidate)
        {
          ++count;
        }
        else
        {
          candidate = current.region;
          count = 1;
        }
        if (count >= confirm_count)
        {
          RCLCPP_INFO(
            get_logger(),
            "颜色识别: parcel=%s %s色[%s] -> %s，置信度=%.2f，基座坐标=(%.3f, %.3f)",
            _parcel.c_str(), current.color.c_str(), current.code.c_str(),
            current.region.c_str(), current.confidence, current.x, current.y);
          return current;
        }
      }
      rclcpp::sleep_for(std::chrono::milliseconds(50));
    }
    RCLCPP_ERROR(
      get_logger(),
      "颜色识别超时: parcel=%s，未在 %.1f s 内获得稳定色标（已收到序号 %llu，起始序号 %llu）",
      _parcel.c_str(), timeout.count(),
      static_cast<unsigned long long>(last_seq),
      static_cast<unsigned long long>(start_seq));
    return RegionResult{};
  }

  bool waitForOutfeed(const std::vector<std::string> &_order)
  {
    const auto timeout =
      std::chrono::duration<double>(get_parameter("outfeed_timeout").as_double());
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    const double y_min = get_parameter("outfeed_y_min").as_double();
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    {
      bool all_ok = true;
      for (const auto &parcel : _order)
      {
        Vec3 pose;
        if (!getPose(parcel, pose) || pose.y < y_min || pose.z > 0.80)
        {
          all_ok = false;
          break;
        }
      }
      if (all_ok)
      {
        RCLCPP_INFO(get_logger(), "地区传送带: 6 个包裹均已到达末端通道");
        return true;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(100));
    }

    for (const auto &parcel : _order)
    {
      Vec3 pose;
      if (getPose(parcel, pose))
      {
        RCLCPP_ERROR(
          get_logger(), "Outfeed timeout: %s at (%.3f, %.3f, %.3f)",
          parcel.c_str(), pose.x, pose.y, pose.z);
      }
    }
    return false;
  }

  void logSummary()
  {
    RCLCPP_INFO(get_logger(), "========== 分拣结果汇总 ==========");
    for (const auto &result : results_)
    {
      Vec3 pose;
      const bool has_pose = getPose(result.parcel, pose);
      RCLCPP_INFO(
        get_logger(),
        "%s | %s（%s色 %s）| %.1f kg | %s | 通道x=%.3f | 最终位姿(%.3f, %.3f, %.3f)",
        result.parcel.c_str(), result.region.c_str(), result.color.c_str(),
        result.code.c_str(), result.mass_kg, result.weight_class.c_str(),
        result.lane_x,
        has_pose ? pose.x : 0.0, has_pose ? pose.y : 0.0,
        has_pose ? pose.z : 0.0);
    }
    RCLCPP_INFO(
      get_logger(), "统计: 共 %zu 个包裹（1kg 轻物×3，5kg 重物×3，阈值 3kg）",
      results_.size());
  }

  bool moveHome()
  {
    const double j2 = get_parameter("home_j2").as_double() * kDegToRad;
    const double j3 = get_parameter("home_j3").as_double() * kDegToRad;
    const double j5 = get_parameter("home_j5").as_double() * kDegToRad;
    std::vector<double> home{0.0, j2, j3, 0.0, j5, 0.0};
    arm_->setStartStateToCurrentState();
    arm_->setJointValueTarget(home);
    if (!static_cast<bool>(arm_->move()))
    {
      RCLCPP_ERROR(get_logger(), "Failed to move home");
      return false;
    }
    return true;
  }

  bool moveToPose(const geometry_msgs::msg::Pose &_pose, const std::string &_label)
  {
    for (int attempt = 1; attempt <= 3; ++attempt)
    {
      arm_->setStartStateToCurrentState();
      arm_->setPoseTarget(_pose);
      const auto result = arm_->move();
      arm_->clearPoseTargets();
      if (static_cast<bool>(result))
      {
        RCLCPP_INFO(get_logger(), "OK: %s (attempt %d)", _label.c_str(), attempt);
        return true;
      }
      RCLCPP_WARN(
        get_logger(), "Failed: %s (attempt %d/3), retrying...",
        _label.c_str(), attempt);
      rclcpp::sleep_for(std::chrono::milliseconds(500));
    }
    RCLCPP_ERROR(get_logger(), "Failed: %s after 3 attempts", _label.c_str());
    return false;
  }

  static geometry_msgs::msg::Pose makeTopDownPose(double x, double y, double z)
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    pose.orientation.x = 1.0;
    pose.orientation.y = 0.0;
    pose.orientation.z = 0.0;
    pose.orientation.w = 0.0;
    return pose;
  }

  void publishState(const std::string &_state)
  {
    std_msgs::msg::String msg;
    msg.data = _state;
    state_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "[STATE] %s", _state.c_str());
  }

  void commandGripper(double position, int settle_ms)
  {
    trajectory_msgs::msg::JointTrajectory trajectory;
    trajectory.joint_names = {"gripper_left_joint", "gripper_right_joint"};
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {position, position};
    point.time_from_start.sec = 0;
    point.time_from_start.nanosec = 400000000;
    trajectory.points.push_back(point);
    gripper_cmd_pub_->publish(trajectory);
    rclcpp::sleep_for(std::chrono::milliseconds(settle_ms));
  }

  void openGripper()
  {
    commandGripper(get_parameter("gripper_open").as_double(), 500);
    RCLCPP_INFO(get_logger(), "夹爪 OPEN");
  }

  void closeGripper()
  {
    commandGripper(get_parameter("gripper_close").as_double(), 900);
    RCLCPP_INFO(get_logger(), "夹爪 CLOSED");
  }

  void attachParcel(const std::string &_parcel)
  {
    ignition::msgs::StringMsg msg;
    msg.set_data(_parcel);
    attach_pub_.Publish(msg);
    RCLCPP_INFO(get_logger(), "夹爪闭合，夹取保持 ATTACH -> %s", _parcel.c_str());
  }

  void detachParcel(const std::string &_parcel)
  {
    ignition::msgs::StringMsg msg;
    msg.set_data(_parcel);
    detach_pub_.Publish(msg);
    RCLCPP_INFO(get_logger(), "释放 DETACH -> %s", _parcel.c_str());
  }

  std::string base_frame_;
  std::atomic<bool> start_requested_{false};
  std::mutex mutex_;
  std::map<std::string, std::string> weight_class_by_parcel_;
  std::map<std::string, double> weight_mass_by_parcel_;
  uint64_t region_seq_{0};
  std::string last_region_;
  std::string last_region_code_;
  std::string last_region_color_;
  double last_region_x_{0.0};
  double last_region_y_{0.0};
  float last_region_conf_{0.0f};
  std::mutex pose_mutex_;
  std::map<std::string, Vec3> poses_;
  std::vector<ParcelResult> results_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<abbsort_msgs::msg::WeightResult>::SharedPtr weight_sub_;
  rclcpp::Subscription<abbsort_msgs::msg::DetectedParcel>::SharedPtr region_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr gripper_cmd_pub_;
  std::shared_ptr<ignition::transport::Node> gz_node_;
  ignition::transport::Node::Publisher attach_pub_;
  ignition::transport::Node::Publisher detach_pub_;
  std::unique_ptr<mgi::MoveGroupInterface> arm_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SortingFsm>(rclcpp::NodeOptions());
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});
  node->run();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
