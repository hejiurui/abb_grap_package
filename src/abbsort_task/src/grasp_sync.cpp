#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/pose.pb.h>
#include <ignition/transport/Node.hh>

class GraspSync : public rclcpp::Node
{
public:
  GraspSync()
  : Node("grasp_sync")
  {
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<std::string>("tcp_frame", "gripper_tcp");
    declare_parameter<double>("base_x", 0.15);
    declare_parameter<double>("base_y", 0.05);
    declare_parameter<double>("base_z", 0.45);
    declare_parameter<std::string>("set_pose_service", "/world/abbsort_world/set_pose");
    declare_parameter<double>("update_rate", 60.0);

    base_frame_ = get_parameter("base_frame").as_string();
    tcp_frame_ = get_parameter("tcp_frame").as_string();
    set_pose_service_ = get_parameter("set_pose_service").as_string();
    base_x_ = get_parameter("base_x").as_double();
    base_y_ = get_parameter("base_y").as_double();
    base_z_ = get_parameter("base_z").as_double();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    gz_node_ = std::make_shared<ignition::transport::Node>();

    const std::map<std::string, std::string> models{
      {"sd", "parcel_sd"}, {"hb", "parcel_hb"}, {"hn", "parcel_hn"}};
    for (const auto & entry : models) {
      const std::string & code = entry.first;
      const std::string & model = entry.second;
      attach_subs_[code] = create_subscription<std_msgs::msg::Empty>(
        "/gripper/attach_" + code, 10,
        [this, model](const std_msgs::msg::Empty::SharedPtr) {
          active_model_ = model;
          RCLCPP_INFO(get_logger(), "Kinematic grasp ON: %s", model.c_str());
        });
      detach_subs_[code] = create_subscription<std_msgs::msg::Empty>(
        "/gripper/detach_" + code, 10,
        [this, model](const std_msgs::msg::Empty::SharedPtr) {
          if (active_model_ == model) {
            bool final_pose_ok = false;
            for (int attempt = 0; attempt < 5 && !final_pose_ok; ++attempt) {
              final_pose_ok = sendTcpPose(model);
              if (!final_pose_ok) {
                rclcpp::sleep_for(std::chrono::milliseconds(50));
              }
            }
            active_model_.clear();
            RCLCPP_INFO(
              get_logger(), "Kinematic grasp OFF: %s (final pose %s)",
              model.c_str(), final_pose_ok ? "ok" : "failed");
          }
        });
    }

    const double rate = get_parameter("update_rate").as_double();
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate),
      std::bind(&GraspSync::tick, this));
    RCLCPP_INFO(get_logger(), "grasp_sync ready at %.1f Hz", rate);
  }

private:
  void tick()
  {
    if (active_model_.empty()) {
      return;
    }

    if (!sendTcpPose(active_model_)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Gazebo set_pose request failed");
    }
  }

  bool sendTcpPose(const std::string & model)
  {
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_->lookupTransform(base_frame_, tcp_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "TCP lookup failed: %s", ex.what());
      return false;
    }

    ignition::msgs::Pose request;
    request.set_name(model);
    request.mutable_position()->set_x(base_x_ + transform.transform.translation.x);
    request.mutable_position()->set_y(base_y_ + transform.transform.translation.y);
    request.mutable_position()->set_z(base_z_ + transform.transform.translation.z);
    const auto & rotation = transform.transform.rotation;
    request.mutable_orientation()->set_x(rotation.x);
    request.mutable_orientation()->set_y(rotation.y);
    request.mutable_orientation()->set_z(rotation.z);
    request.mutable_orientation()->set_w(rotation.w);

    ignition::msgs::Boolean reply;
    bool result = false;
    if (!gz_node_->Request(set_pose_service_, request, 500, reply, result) || !result) {
      return false;
    }
    return true;
  }

  std::string base_frame_;
  std::string tcp_frame_;
  std::string set_pose_service_;
  double base_x_{0.15};
  double base_y_{0.05};
  double base_z_{0.45};
  std::string active_model_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<ignition::transport::Node> gz_node_;
  std::map<std::string, rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr> attach_subs_;
  std::map<std::string, rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr> detach_subs_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GraspSync>());
  rclcpp::shutdown();
  return 0;
}
