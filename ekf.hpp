#pragma once
#include <Eigen/Dense>
#include <cmath>

namespace ekf_fusion {

inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// Planar EKF. State: [x, y, yaw, v, w, gyro_bias]
class Ekf {
public:
  enum { X, Y, YAW, V, W, BG, N };
  using Vec = Eigen::Matrix<double, N, 1>;
  using Mat = Eigen::Matrix<double, N, N>;

  Ekf() {
    x_.setZero();
    P_.setZero();
    P_.diagonal() << 1e-6, 1e-6, 1e-6, 1e-2, 1e-2, 1e-3;
  }

  // Constant-velocity unicycle model (midpoint integration).
  // qv, qw: acceleration noise densities; qb: gyro bias random walk.
  void predict(double dt, double qv, double qw, double qb) {
    if (dt <= 0.0) return;
    const double mid = x_(YAW) + 0.5 * x_(W) * dt;
    const double c = std::cos(mid), s = std::sin(mid), v = x_(V);

    Mat F = Mat::Identity();
    F(X, YAW) = -v * s * dt;
    F(X, V) = c * dt;
    F(X, W) = -0.5 * v * s * dt * dt;
    F(Y, YAW) = v * c * dt;
    F(Y, V) = s * dt;
    F(Y, W) = 0.5 * v * c * dt * dt;
    F(YAW, W) = dt;

    x_(X) += v * c * dt;
    x_(Y) += v * s * dt;
    x_(YAW) = wrap(x_(YAW) + x_(W) * dt);

    Mat Q = Mat::Zero();
    Q(V, V) = qv * dt;
    Q(W, W) = qw * dt;
    Q(BG, BG) = qb * dt;
    P_ = F * P_ * F.transpose() + Q;
  }

  void updateGyro(double z, double var) {   // z = w + bias
    Row H = Row::Zero();
    H(W) = 1.0; H(BG) = 1.0;
    update(H, z - (x_(W) + x_(BG)), var);
  }
  void updateSpeed(double z, double var) { scalar(V, z, var); }
  void updateYawRate(double z, double var) { scalar(W, z, var); }

  const Vec & state() const { return x_; }
  const Mat & cov() const { return P_; }

private:
  using Row = Eigen::Matrix<double, 1, N>;
  void scalar(int i, double z, double var) {
    Row H = Row::Zero();
    H(i) = 1.0;
    update(H, z - x_(i), var);
  }
  void update(const Row & H, double innovation, double var) {
    const double S = (H * P_ * H.transpose())(0, 0) + var;
    const Vec K = P_ * H.transpose() / S;
    x_ += K * innovation;
    x_(YAW) = wrap(x_(YAW));
    const Mat IKH = Mat::Identity() - K * H;
    P_ = IKH * P_ * IKH.transpose() + K * var * K.transpose();  // Joseph form
  }
  Vec x_;
  Mat P_;
};

}  // namespace ekf_fusion
