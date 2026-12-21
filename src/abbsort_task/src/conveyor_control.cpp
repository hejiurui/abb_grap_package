#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <gazebo_msgs/srv/set_entity_state.hpp>

class ConveyorControl : public rclcpp::Node
{
public:
  ConveyorControl()
  : Node("conveyor_control")
  {
    declare_parameter<std::string>("entity_name", "parcel_sd");
    declare_parameter<double>("speed", 0.10);
    declare_parameter<double>("stop_x", 0.0);
    declare_parameter<double>("conveyor_y", 0.48);
    declare_parameter<double>("conveyor_z", 0.63);
    declare_parameter<double>("update_rate", 30.0);
    declare_parameter<std::string>("start_topic", "/conveyor/infeed/cmd");
    entity_ = get_parameter("entity_name").as_string();
    speed_ = get_parameter("speed").as_double();
    stop_x_ = get_parameter("stop_x").as_double();
    y_ = get_parameter("conveyor_y").as_double();
    z_ = get_parameter("conveyor_z").as_double();

    client_ = create_client<gazebo_msgs::srv::SetEntityState>("/set_entity_state");
    sub_ = create_subscription<std_msgs::msg::Bool>(
      get_parameter("start_topic").as_string(), 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        running_ = msg->data;
        RCLCPP_INFO(get_logger(), "Conveyor %s", running_ ? "START" : "STOP");
      });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / get_parameter("update_rate").as_double()), [this]() {tick();});
    RCLCPP_INFO(get_logger(), "conveyor_control started entity=%s speed=%.2f", entity_.c_str(), speed_);
  }

private:
  void tick()
  {
    if (!running_) return;
    if (!client_->wait_for_service(std::chrono::seconds(1))) return;
    auto req = std::make_shared<gazebo_msgs::srv::SetEntityState::Request>();
    req->state.name = entity_;
    x_ += speed_ / get_parameter("update_rate").as_double();
    if (x_ >= stop_x_) { x_ = stop_x_; running_ = false; RCLCPP_INFO(get_logger(), "Reached stop_x=%.2f", x_); }
    req->state.pose.position.x = x_;
    req->state.pose.position.y = y_;
    req->state.pose.position.z = z_;
    req->state.reference_frame = "world";
    client_->async_send_request(req);
  }

  std::string entity_;
  double speed_, stop_x_, y_, z_, x_{-0.50};
  bool running_{false};
  rclcpp::Client<gazebo_msgs::srv::SetEntityState>::SharedPtr client_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ConveyorControl>());
  rclcpp::shutdown();
  return 0;
}
