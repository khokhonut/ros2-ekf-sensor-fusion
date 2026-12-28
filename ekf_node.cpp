// EKF sensor fusion + pure-pursuit tracking of a 50 m figure-eight.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "ekf_fusion/ekf.hpp"

using namespace std::chrono_literals;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::Imu;

class EkfNode : public rclcpp::Node {
public:
  EkfNode() : Node("ekf_node"), tf_(this) {
    qv_ = declare_parameter("q_v", 0.5);
    qw_ = declare_parameter("q_w", 2.0);
    qb_ = declare_parameter("q_bias", 1e-8);
    r_gyro_ = declare_parameter("r_gyro", 1e-4);
    r_v_ = declare_parameter("r_v", 4e-4);
    r_w_ = declare_parameter("r_wheel_w", 2.5e-3);
    r_w_scale_ = declare_parameter("r_wheel_w_scale", 0.05);
    speed_ = declare_parameter("speed", 0.5);
    lookahead_ = declare_parameter("lookahead", 0.6);
    calib_s_ = declare_parameter("calibration_seconds", 5.0);

    // Sensors: best effort, keep-last. A late sample is worthless, do not retransmit.
    imu_sub_ = create_subscription<Imu>(
      "imu/data", rclcpp::SensorDataQoS().keep_last(50),
      [this](const Imu & m) { onImu(m); });
    odom_sub_ = create_subscription<Odometry>(
      "wheel/odom", rclcpp::SensorDataQoS(),
      [this](const Odometry & m) { onOdom(m); });

    // Outputs: reliable. The path is latched for late joiners such as RViz.
    odom_pub_ = create_publisher<Odometry>("ekf/odom", rclcpp::QoS(10).reliable());
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", rclcpp::QoS(10).reliable());
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("waypoints", latched);
    done_pub_ = create_publisher<std_msgs::msg::Bool>("mission_done", latched);

    buildFigureEight();

    // Wall timers: they fire on real time even when /clock is simulated.
    out_timer_ = create_wall_timer(20ms, [this] { publishEstimate(); });
    ctl_timer_ = create_wall_timer(50ms, [this] { control(); });
  }

private:
  // Two tangent circles, 25 m circumference each: exactly 50 m.
  void buildFigureEight() {
    const double r = 25.0 / (2.0 * M_PI);
    nav_msgs::msg::Path path;
    path.header.frame_id = "odom";
    for (int i = 0; i <= 1000; ++i) {
      const double s = 0.05 * i;
      const double a = (s <= 25.0 ? s : s - 25.0) / r;
      const double side = s <= 25.0 ? 1.0 : -1.0;
      geometry_msgs::msg::PoseStamped p;
      p.header.frame_id = "odom";
      p.pose.position.x = r * std::sin(a);
      p.pose.position.y = side * r * (1.0 - std::cos(a));
      path.poses.push_back(p);
    }
    path_ = path.poses;
    path_pub_->publish(path);
  }

  // Advance the filter to a measurement stamp. Late samples update without predicting.
  void predictTo(const rclcpp::Time & t) {
    if (!started_) { start_ = stamp_ = t; started_ = true; return; }
    const double dt = (t - stamp_).seconds();
    if (dt > 0.0) {
      ekf_.predict(std::min(dt, 0.1), qv_, qw_, qb_);
      stamp_ = t;
    }
  }

  void onImu(const Imu & m) {
    predictTo(m.header.stamp);
    // While standing still, pin w = 0 on EVERY sample so the whole gyro reading goes to the
    // bias. Doing this only at 30 Hz lets process noise on w absorb most of it.
    if (stationary_) ekf_.updateYawRate(0.0, 1e-8);
    ekf_.updateGyro(m.angular_velocity.z, r_gyro_);
  }

  void onOdom(const Odometry & m) {
    predictTo(m.header.stamp);
    const double v = m.twist.twist.linear.x;
    const double w = m.twist.twist.angular.z;
    stationary_ = std::abs(v) < 1e-3 && std::abs(w) < 1e-3;
    if (stationary_) {
      // Zero-velocity update: standing still makes the gyro bias observable.
      ekf_.updateSpeed(0.0, 1e-8);
      ekf_.updateYawRate(0.0, 1e-8);
    } else {
      ekf_.updateSpeed(v, r_v_);
      // Wheel yaw rate suffers from slip and track-width error: trust it less in turns.
      ekf_.updateYawRate(w, r_w_ + r_w_scale_ * w * w);
    }
  }

  void publishEstimate() {
    if (!started_ || stamp_ == published_) return;
    published_ = stamp_;
    const auto & x = ekf_.state();
    const auto & P = ekf_.cov();

    Odometry o;
    o.header.stamp = stamp_;
    o.header.frame_id = "odom";
    o.child_frame_id = "base_link";
    o.pose.pose.position.x = x(ekf_fusion::Ekf::X);
    o.pose.pose.position.y = x(ekf_fusion::Ekf::Y);
    o.pose.pose.orientation.z = std::sin(x(ekf_fusion::Ekf::YAW) / 2.0);
    o.pose.pose.orientation.w = std::cos(x(ekf_fusion::Ekf::YAW) / 2.0);
    o.twist.twist.linear.x = x(ekf_fusion::Ekf::V);
    o.twist.twist.angular.z = x(ekf_fusion::Ekf::W);
    // ROS 6x6 row-major covariance: x=0, y=1, yaw=5
    const int ros[3] = {0, 1, 5};
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) o.pose.covariance[ros[i] * 6 + ros[j]] = P(i, j);
    odom_pub_->publish(o);

    geometry_msgs::msg::TransformStamped t;
    t.header = o.header;
    t.child_frame_id = o.child_frame_id;
    t.transform.translation.x = o.pose.pose.position.x;
    t.transform.translation.y = o.pose.pose.position.y;
    t.transform.rotation = o.pose.pose.orientation;
    tf_.sendTransform(t);
  }

  void control() {
    geometry_msgs::msg::Twist cmd;
    if (!started_ || (stamp_ - start_).seconds() < calib_s_ || done_) {
      cmd_pub_->publish(cmd);  // hold still
      return;
    }
    const auto & x = ekf_.state();
    auto dist = [&](size_t i) {
      return std::hypot(path_[i].pose.position.x - x(0), path_[i].pose.position.y - x(1));
    };
    // Search only a short window ahead so the crossing cannot make us switch lobes.
    size_t best = idx_;
    for (size_t i = idx_; i < std::min(idx_ + 40, path_.size()); ++i)
      if (dist(i) < dist(best)) best = i;
    idx_ = best;

    if (idx_ + 4 >= path_.size()) {
      done_ = true;
      std_msgs::msg::Bool b;
      b.data = true;
      done_pub_->publish(b);
      RCLCPP_INFO(get_logger(), "Figure-eight complete");
    } else {
      size_t g = idx_;
      while (g + 1 < path_.size() && dist(g) < lookahead_) ++g;
      const double alpha = ekf_fusion::wrap(
        std::atan2(path_[g].pose.position.y - x(1), path_[g].pose.position.x - x(0)) - x(2));
      cmd.linear.x = speed_;
      cmd.angular.z = 2.0 * speed_ * std::sin(alpha) / std::max(dist(g), 0.1);
    }
    cmd_pub_->publish(cmd);
  }

  ekf_fusion::Ekf ekf_;
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_pub_;
  rclcpp::TimerBase::SharedPtr out_timer_, ctl_timer_;
  std::vector<geometry_msgs::msg::PoseStamped> path_;
  rclcpp::Time start_{0, 0, RCL_ROS_TIME}, stamp_{0, 0, RCL_ROS_TIME}, published_{0, 0, RCL_ROS_TIME};
  bool started_{false}, done_{false}, stationary_{false};
  size_t idx_{0};
  double qv_, qw_, qb_, r_gyro_, r_v_, r_w_, r_w_scale_, speed_, lookahead_, calib_s_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EkfNode>());  // single-threaded: no locks needed
  rclcpp::shutdown();
}
