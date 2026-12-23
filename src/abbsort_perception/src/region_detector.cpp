#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <abbsort_msgs/msg/detected_parcel.hpp>

class RegionDetector : public rclcpp::Node
{
public:
  RegionDetector()
  : Node("region_detector")
  {
    plane_z_ = declare_parameter<double>("plane_z", 0.263);
    min_area_ = declare_parameter<double>("min_area", 80.0);
    image_topic_ = declare_parameter<std::string>("image_topic", "/camera/image_raw");
    camera_info_topic_ = declare_parameter<std::string>("camera_info_topic", "/camera/camera_info");
    optical_frame_ = declare_parameter<std::string>("optical_frame", "camera_link_optical");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    pick_x_ = declare_parameter<double>("pick_x", -0.45);
    pick_y_ = declare_parameter<double>("pick_y", 0.15);
    pick_radius_x_ = declare_parameter<double>("pick_radius_x", 0.13);
    pick_radius_y_ = declare_parameter<double>("pick_radius_y", 0.15);

    color_to_region_ = {
      {"R", {"SD", "\xe5\xb1\xb1\xe4\xb8\x9c"}},
      {"G", {"HB", "\xe6\xb2\xb3\xe5\x8c\x97"}},
      {"B", {"HN", "\xe6\xb2\xb3\xe5\x8d\x97"}},
    };
    color_ranges_ = {
      {"R", {{cv::Scalar(0, 120, 100), cv::Scalar(8, 255, 255)},
             {cv::Scalar(172, 120, 100), cv::Scalar(179, 255, 255)}}},
      {"G", {{cv::Scalar(45, 100, 80), cv::Scalar(80, 255, 255)}}},
      {"B", {{cv::Scalar(95, 100, 80), cv::Scalar(130, 255, 255)}}},
    };

    parcel_pub_ = create_publisher<abbsort_msgs::msg::DetectedParcel>("/sorting/region", 10);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, true);

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_, rclcpp::QoS(1),
      [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        if (msg->k[0] > 0.0) {
          fx_ = msg->k[0]; fy_ = msg->k[4]; cx_ = msg->k[2]; cy_ = msg->k[5];
        }
      });

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, 10,
      std::bind(&RegionDetector::imageCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Region Detector started (plane_z=%.3f, pick=(%.2f, %.2f), roi=%.2fx%.2f)",
      plane_z_, pick_x_, pick_y_, pick_radius_x_, pick_radius_y_);
  }

private:
  bool lookupBaseFromOptical(geometry_msgs::msg::TransformStamped & t)
  {
    try {
      t = tf_buffer_->lookupTransform(base_frame_, optical_frame_, tf2::TimePointZero, tf2::durationFromSec(1.0));
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF lookup failed: %s", e.what());
      return false;
    }
  }

  bool pixelToBase(double u, double v, const geometry_msgs::msg::TransformStamped & t, tf2::Vector3 & out) const
  {
    const tf2::Quaternion q(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w);
    const tf2::Matrix3x3 rot(q);
    const tf2::Vector3 trans(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
    const double dx = (u - cx_) / fx_;
    const double dy = (v - cy_) / fy_;
    const tf2::Vector3 dir = rot * tf2::Vector3(dx, dy, 1.0);
    if (std::abs(dir.z()) < 1e-6) return false;
    const double s = (plane_z_ - trans.z()) / dir.z();
    if (s < 0.0 || s > 5.0) return false;
    out = trans + dir * s;
    out[2] = plane_z_;
    return true;
  }

  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    cv::Mat frame;
    try {
      frame = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(get_logger(), "Failed to convert image: %s", e.what());
      return;
    }
    cv::Mat hsv;
    cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
    geometry_msgs::msg::TransformStamped t;
    const bool tf_ok = lookupBaseFromOptical(t);
    if (!tf_ok) return;
    for (const auto & [color_id, region_pair] : color_to_region_) {
      const auto & [code, region] = region_pair;
      cv::Mat mask = cv::Mat::zeros(hsv.size(), CV_8UC1);
      for (const auto & range : color_ranges_[color_id]) {
        cv::Mat partial;
        cv::inRange(hsv, range.first, range.second, partial);
        cv::bitwise_or(mask, partial, mask);
      }
      cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);
      cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 2);
      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
      for (const auto & cnt : contours) {
        const double area = cv::contourArea(cnt);
        if (area <= min_area_) continue;
        const cv::Rect box = cv::boundingRect(cnt);
        const double u = box.x + box.width / 2.0;
        const double v = box.y + box.height / 2.0;
        tf2::Vector3 pt_base;
        if (!pixelToBase(u, v, t, pt_base)) continue;
        if (std::abs(pt_base.x() - pick_x_) > pick_radius_x_ ||
            std::abs(pt_base.y() - pick_y_) > pick_radius_y_)
        {
          continue;
        }
        abbsort_msgs::msg::DetectedParcel out;
        out.header.stamp = msg->header.stamp;
        out.header.frame_id = base_frame_;
        out.region_id = region;
        out.code_id = code;
        out.color_id = color_id;
        out.position.x = pt_base.x();
        out.position.y = pt_base.y();
        out.position.z = pt_base.z();
        out.confidence = static_cast<float>(std::min(1.0, area / 3000.0));
        parcel_pub_->publish(out);
        const auto now = std::chrono::steady_clock::now();
        if (code != last_log_code_ ||
            std::chrono::duration<double>(now - last_log_time_).count() > 1.0)
        {
          RCLCPP_INFO(
            get_logger(), "颜色识别: %s色 [%s] -> %s，像素面积=%.0f，基座坐标=(%.3f, %.3f)",
            color_id.c_str(), code.c_str(), region.c_str(), area,
            out.position.x, out.position.y);
          last_log_code_ = code;
          last_log_time_ = now;
        }
      }
    }
  }

  double fx_{585.0}, fy_{588.0}, cx_{320.0}, cy_{160.0};
  double plane_z_, min_area_;
  double pick_x_{0.0}, pick_y_{0.0}, pick_radius_x_{0.13}, pick_radius_y_{0.15};
  std::string image_topic_, camera_info_topic_, optical_frame_, base_frame_;
  std::map<std::string, std::pair<std::string, std::string>> color_to_region_;
  std::map<std::string, std::vector<std::pair<cv::Scalar, cv::Scalar>>> color_ranges_;
  std::string last_log_code_;
  std::chrono::steady_clock::time_point last_log_time_{};
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Publisher<abbsort_msgs::msg::DetectedParcel>::SharedPtr parcel_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RegionDetector>());
  rclcpp::shutdown();
  return 0;
}
