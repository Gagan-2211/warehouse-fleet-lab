// Depth image + camera_info + TF -> wdl_msgs/TargetPose. Uses no simulator ground truth.
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <cstring>
#include <limits>
#include <memory>
#include <random>
#include <tf2_eigen/tf2_eigen.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "wdl_msgs/msg/target_pose.hpp"
#include "wdl_perception/tote_pose.hpp"

class TotePoseNode : public rclcpp::Node
{
public:
  TotePoseNode()
  : Node("tote_pose"), tf_(get_clock()), listener_(tf_)
  {
    base_ = declare_parameter("base_frame", "base_footprint");
    period_ = declare_parameter("period", 0.09);
    // Test only. The simulated depth sensor is noise-free, so evaluation adds structured-light style noise here:
    // sigma = scale * (0.0012 + 0.0019 (z - 0.4)^2) metres, plus random missing pixels. 0 disables it (real sensor).
    noise_ = declare_parameter("test_noise_scale", 0.0);
    dropout_ = declare_parameter("test_dropout", 0.0);
    rng_.seed(static_cast<unsigned>(declare_parameter("test_noise_seed", 1)));
    pub_ = create_publisher<wdl_msgs::msg::TargetPose>("target_pose", 10);
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>("camera_info", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {info_ = m;});
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>("depth", rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) {on_depth(*m);});
  }

private:
  void on_depth(const sensor_msgs::msg::Image & m)
  {
    const double t = rclcpp::Time(m.header.stamp).seconds();
    if (!info_ || (t >= last_ && t - last_ < period_)) {return;}
    std::vector<float> d(static_cast<size_t>(m.width) * m.height);
    if (m.encoding == "32FC1" && m.data.size() >= m.step * m.height && m.step >= m.width * 4) {
      for (uint32_t r = 0; r < m.height; ++r) {std::memcpy(&d[r * m.width], &m.data[r * m.step], m.width * 4);}
    } else if (m.encoding == "16UC1" && m.data.size() >= m.step * m.height && m.step >= m.width * 2) {
      for (uint32_t r = 0; r < m.height; ++r) {                                  // millimetres
        for (uint32_t c = 0; c < m.width; ++c) {
          uint16_t mm; std::memcpy(&mm, &m.data[r * m.step + c * 2], 2); d[r * m.width + c] = mm * 0.001f;
        }
      }
    } else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "unsupported depth image: %s", m.encoding.c_str());
      return;
    }
    if (noise_ > 0 || dropout_ > 0) {
      std::normal_distribution<float> g(0, 1); std::uniform_real_distribution<double> u(0, 1);
      for (float & z : d) {
        if (dropout_ > 0 && u(rng_) < dropout_) {z = std::numeric_limits<float>::quiet_NaN(); continue;}
        z += static_cast<float>(noise_ * (0.0012 + 0.0019 * (z - 0.4) * (z - 0.4))) * g(rng_);
      }
    }
    Eigen::Isometry3d base_T_cam;
    try {
      base_T_cam = tf2::transformToEigen(tf_.lookupTransform(base_, m.header.frame_id, tf2_ros::fromMsg(m.header.stamp)));
    } catch (const tf2::TransformException &) {
      // The camera only moves relative to the base with the head, which is still during docking.
      try {
        base_T_cam = tf2::transformToEigen(tf_.lookupTransform(base_, m.header.frame_id, tf2::TimePointZero));
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "camera transform: %s", e.what());
        return;
      }
    }
    last_ = t;
    const auto w0 = std::chrono::steady_clock::now();
    const wdl::Intrinsics k{info_->k[0], info_->k[4], info_->k[2], info_->k[5]};
    const auto r = wdl::estimate_tote(d.data(), m.width, m.height, k, base_T_cam, params_);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count();
    if (!r.ok) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "no tote: %s", r.reason.c_str());
      return;
    }
    wdl_msgs::msg::TargetPose o;
    o.header = m.header;
    o.pose = tf2::toMsg(base_T_cam.inverse() * r.base_T_tote);
    o.confidence = r.confidence; o.median_depth = r.median_depth; o.processing_ms = ms; o.method = "geometric_icp";
    pub_->publish(o);
    RCLCPP_DEBUG(get_logger(), "conf %.2f cover %.2f fit %.2f margin %.2f", r.confidence, r.coverage, r.data_fit, r.margin);
  }

  std::string base_;
  double period_, last_{-1e9}, noise_, dropout_;
  std::mt19937 rng_;
  wdl::ToteParams params_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  rclcpp::Publisher<wdl_msgs::msg::TargetPose>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TotePoseNode>());
  rclcpp::shutdown();
}
