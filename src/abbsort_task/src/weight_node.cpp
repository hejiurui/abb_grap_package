#include <cmath>
#include <chrono>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <abbsort_msgs/msg/weight_result.hpp>

class WeightNode : public rclcpp::Node
{
public:
  WeightNode()
  : Node("weight_node")
  {
    declare_parameter<std::string>("parcel_frame", "parcel_sd");
    declare_parameter<std::string>("parcel_id", "");
    declare_parameter<std::string>("region_id", "山东");
    declare_parameter<double>("mass_kg", 1.0);
    declare_parameter<double>("platform_x", -0.40);
    declare_parameter<double>("platform_y", 0.48);
    declare_parameter<double>("platform_z_min", 0.60);
    declare_parameter<double>("platform_z_max", 0.70);
    declare_parameter<double>("platform_tolerance_xy", 0.10);
    declare_parameter<int>("stable_frames", 10);
    declare_parameter<double>("heavy_threshold_kg", 3.0);

    parcel_link_ = get_parameter("parcel_frame").as_string();
    parcel_id_ = get_parameter("parcel_id").as_string();
    if (parcel_id_.empty()) {
      parcel_id_ = parcel_link_;
    }
    region_id_ = get_parameter("region_id").as_string();
    mass_kg_ = get_parameter("mass_kg").as_double();

    weight_pub_ = create_publisher<abbsort_msgs::msg::WeightResult>("/sorting/weight", 10);
    pose_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/world/abbsort_world/pose/info", 10,
      [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {onPose(msg);});

    RCLCPP_INFO(
      get_logger(), "weight_node started: id=%s frame=%s region=%s mass=%.3f kg",
      parcel_id_.c_str(), parcel_link_.c_str(), region_id_.c_str(), mass_kg_);
  }

private:
  void onPose(const tf2_msgs::msg::TFMessage::SharedPtr msg)
  {
    for (const auto & transform : msg->transforms) {
      if (transform.child_frame_id != parcel_link_) {
        continue;
      }

      const double x = transform.transform.translation.x;
      const double y = transform.transform.translation.y;
      const double z = transform.transform.translation.z;
      const double tolerance = get_parameter("platform_tolerance_xy").as_double();
      const bool on_platform =
        std::fabs(x - get_parameter("platform_x").as_double()) < tolerance &&
        std::fabs(y - get_parameter("platform_y").as_double()) < tolerance &&
        z > get_parameter("platform_z_min").as_double() &&
        z < get_parameter("platform_z_max").as_double();

      if (on_platform) {
        if (++stable_count_ >= get_parameter("stable_frames").as_int()) {
          const auto now_time = std::chrono::steady_clock::now();
          if (!published_ ||
            now_time - last_publish_time_ >= std::chrono::seconds(1))
          {
            const bool announce = !published_;
            publishWeight(z, announce);
            published_ = true;
            last_publish_time_ = now_time;
          }
        }
      } else {
        stable_count_ = 0;
        published_ = false;
      }
      return;
    }
  }

  void publishWeight(double z, bool announce)
  {
    const std::string cls = classify(mass_kg_);
    abbsort_msgs::msg::WeightResult out;
    out.header.stamp = now();
    out.parcel_id = parcel_id_;
    out.region_id = region_id_;
    out.weight_class = cls;
    out.mass_kg = static_cast<float>(mass_kg_);
    weight_pub_->publish(out);
    if (announce) {
      RCLCPP_INFO(
        get_logger(), "[%s] parcel=%s link=%s z=%.3f mass=%.3f kg -> %s",
        region_id_.c_str(), parcel_id_.c_str(), parcel_link_.c_str(),
        z, mass_kg_, cls.c_str());
    }
  }

  std::string classify(double mass) const
  {
    return mass > get_parameter("heavy_threshold_kg").as_double() ? "重物" : "轻物";
  }

  std::string parcel_link_;
  std::string parcel_id_;
  std::string region_id_;
  double mass_kg_{0.15};
  int stable_count_{0};
  bool published_{false};
  std::chrono::steady_clock::time_point last_publish_time_;
  rclcpp::Publisher<abbsort_msgs::msg::WeightResult>::SharedPtr weight_pub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr pose_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WeightNode>());
  rclcpp::shutdown();
  return 0;
}
