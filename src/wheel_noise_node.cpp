// Turns Gazebo's near-perfect DiffDrive odometry into realistic wheel odometry.
#include <cmath>
#include <memory>
#include <random>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

using nav_msgs::msg::Odometry;

class WheelNoise : public rclcpp::Node {
public:
  WheelNoise() : Node("wheel_noise"),
    rng_(declare_parameter("seed", 1)) {
    v_scale_ = declare_parameter("v_scale", 1.01);   // wheel radius error
    w_scale_ = declare_parameter("w_scale", 1.04);   // track width error
    v_std_ = declare_parameter("v_std", 0.02);
    w_std_ = declare_parameter("w_std", 0.04);
    pub_ = create_publisher<Odometry>("wheel/odom", rclcpp::SensorDataQoS());
    sub_ = create_subscription<Odometry>(
      "wheel/odom_ideal", rclcpp::SensorDataQoS(),
      [this](Odometry m) { corrupt(m); });
  }

private:
  void corrupt(Odometry & m) {
    const rclcpp::Time t(m.header.stamp);
    double v = m.twist.twist.linear.x, w = m.twist.twist.angular.z;
    if (std::abs(v) > 1e-3 || std::abs(w) > 1e-3) {  // encoders are silent at rest
      v = v * v_scale_ + v_std_ * n_(rng_);
      w = w * w_scale_ + w_std_ * n_(rng_);
    } else {
      v = w = 0.0;
    }
    if (have_last_) {
      const double dt = (t - last_).seconds();
      const double mid = yaw_ + 0.5 * w * dt;
      x_ += v * std::cos(mid) * dt;
      y_ += v * std::sin(mid) * dt;
      yaw_ += w * dt;
    }
    last_ = t;
    have_last_ = true;
    m.header.frame_id = "odom";
    m.child_frame_id = "base_link";
    m.pose.pose.position.x = x_;
    m.pose.pose.position.y = y_;
    m.pose.pose.orientation.x = m.pose.pose.orientation.y = 0.0;
    m.pose.pose.orientation.z = std::sin(yaw_ / 2.0);
    m.pose.pose.orientation.w = std::cos(yaw_ / 2.0);
    m.twist.twist.linear.x = v;
    m.twist.twist.angular.z = w;
    pub_->publish(m);
  }

  std::mt19937 rng_;
  std::normal_distribution<double> n_{0.0, 1.0};
  rclcpp::Publisher<Odometry>::SharedPtr pub_;
  rclcpp::Subscription<Odometry>::SharedPtr sub_;
  rclcpp::Time last_{0, 0, RCL_ROS_TIME};
  bool have_last_{false};
  double x_{0}, y_{0}, yaw_{0}, v_scale_, w_scale_, v_std_, w_std_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WheelNoise>());
  rclcpp::shutdown();
}
