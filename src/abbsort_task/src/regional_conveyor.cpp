#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/pose.pb.h>
#include <ignition/transport/Node.hh>

class RegionalConveyor : public rclcpp::Node
{
public:
  RegionalConveyor()
  : Node("regional_conveyor")
  {
    declare_parameter<std::string>("code", "sd");
    declare_parameter<std::string>("parcel_frame", "parcel_sd");
    declare_parameter<std::string>("region_id", "山东");
    declare_parameter<double>("mass_kg", 3.0);
    declare_parameter<double>("lane_x", -0.20);
    declare_parameter<double>("lane_offset", 0.085);
    declare_parameter<double>("entry_y", 0.84);
    declare_parameter<double>("end_y", 2.60);
    declare_parameter<double>("belt_top_z", 0.55);
    declare_parameter<double>("parcel_height", 0.16);
    declare_parameter<double>("speed", 0.20);
    declare_parameter<double>("heavy_threshold_kg", 5.0);
    declare_parameter<double>("update_rate", 30.0);
    declare_parameter<std::string>("set_pose_service", "/world/abbsort_world/set_pose");

    code_ = get_parameter("code").as_string();
    parcel_frame_ = get_parameter("parcel_frame").as_string();
    region_id_ = get_parameter("region_id").as_string();
    mass_kg_ = get_parameter("mass_kg").as_double();
    lane_x_ = get_parameter("lane_x").as_double();
    lane_offset_ = get_parameter("lane_offset").as_double();
    entry_y_ = get_parameter("entry_y").as_double();
    end_y_ = get_parameter("end_y").as_double();
    belt_top_z_ = get_parameter("belt_top_z").as_double();
    half_height_ = get_parameter("parcel_height").as_double() * 0.5;
    speed_ = get_parameter("speed").as_double();
    threshold_kg_ = get_parameter("heavy_threshold_kg").as_double();
    update_rate_ = get_parameter("update_rate").as_double();
    set_pose_service_ = get_parameter("set_pose_service").as_string();

    const bool heavy = mass_kg_ > threshold_kg_;
    target_x_ = lane_x_ + (heavy ? lane_offset_ : -lane_offset_);
    gz_node_ = std::make_shared<ignition::transport::Node>();
    pose_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/world/abbsort_world/pose/info", 10,
      [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {onPose(msg);});
    attach_sub_ = create_subscription<std_msgs::msg::Empty>(
      "/gripper/attach_" + code_, 10,
      [this](const std_msgs::msg::Empty::SharedPtr) {
        armed_ = false;
        state_ = State::WAIT_ENTRY;
        RCLCPP_INFO(get_logger(), "Regional conveyor disarmed while grasped");
      });
    detach_sub_ = create_subscription<std_msgs::msg::Empty>(
      "/gripper/detach_" + code_, 10,
      [this](const std_msgs::msg::Empty::SharedPtr) {
        armed_ = true;
        RCLCPP_INFO(get_logger(), "Regional conveyor armed for %s", parcel_frame_.c_str());
      });
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / update_rate_),
      [this]() {tick();});
    RCLCPP_INFO(
      get_logger(), "regional_conveyor %s: lane_x=%.2f target_x=%.2f mass=%.2f kg (%s)",
      code_.c_str(), lane_x_, target_x_, mass_kg_, heavy ? "重物" : "轻物");
  }

private:
  enum class State { WAIT_ENTRY, CONVEY, DONE };

  void onPose(const tf2_msgs::msg::TFMessage::SharedPtr msg)
  {
    for (const auto & transform : msg->transforms) {
      if (transform.child_frame_id == parcel_frame_) {
        last_x_ = transform.transform.translation.x;
        last_y_ = transform.transform.translation.y;
        last_z_ = transform.transform.translation.z;
        has_pose_ = true;
        return;
      }
    }
  }

  void tick()
  {
    if (!armed_ || !has_pose_ || state_ == State::DONE) {
      return;
    }
    const double dt = 1.0 / update_rate_;
    const double belt_z = belt_top_z_ + half_height_;

    switch (state_) {
      case State::WAIT_ENTRY:
        if (std::fabs(last_x_ - target_x_) < 0.18 &&
          std::fabs(last_y_ - entry_y_) < 0.22 &&
          last_z_ > belt_top_z_ - 0.02 &&
          last_z_ < belt_top_z_ + 0.30)
        {
          progress_y_ = std::max(entry_y_, last_y_);
          state_ = State::CONVEY;
          RCLCPP_INFO(get_logger(), "%s: 包裹进入%s皮带", region_id_.c_str(),
            mass_kg_ > threshold_kg_ ? "重物" : "轻物");
        }
        break;
      case State::CONVEY:
        progress_y_ += speed_ * dt;
        if (progress_y_ >= end_y_) {
          progress_y_ = end_y_;
          state_ = State::DONE;
          RCLCPP_INFO(get_logger(), "%s: 包裹到达%s终端通道", region_id_.c_str(),
            mass_kg_ > threshold_kg_ ? "重物" : "轻物");
        }
        setPose(target_x_, progress_y_, belt_z);
        break;
      case State::DONE:
        break;
    }
  }

  void setPose(double x, double y, double z)
  {
    ignition::msgs::Pose request;
    request.set_name(parcel_frame_);
    request.mutable_position()->set_x(x);
    request.mutable_position()->set_y(y);
    request.mutable_position()->set_z(z);
    request.mutable_orientation()->set_w(1.0);

    ignition::msgs::Boolean reply;
    bool result = false;
    if (!gz_node_->Request(set_pose_service_, request, 500, reply, result) || !result) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Gazebo set_pose request failed");
    }
  }

  std::string code_;
  std::string parcel_frame_;
  std::string region_id_;
  std::string set_pose_service_;
  double mass_kg_{3.0};
  double lane_x_{-0.20};
  double lane_offset_{0.085};
  double entry_y_{0.84};
  double end_y_{2.60};
  double belt_top_z_{0.55};
  double half_height_{0.08};
  double speed_{0.20};
  double threshold_kg_{5.0};
  double update_rate_{30.0};
  double progress_y_{0.84};
  double target_x_{0.0};
  double last_x_{0.0};
  double last_y_{0.0};
  double last_z_{0.0};
  bool armed_{false};
  bool has_pose_{false};
  State state_{State::WAIT_ENTRY};
  std::shared_ptr<ignition::transport::Node> gz_node_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr pose_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr attach_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr detach_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RegionalConveyor>());
  rclcpp::shutdown();
  return 0;
}
