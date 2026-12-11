#ifndef MMDETECTION3D_TRACKER__KALMAN_HPP_
#define MMDETECTION3D_TRACKER__KALMAN_HPP_

#include <Eigen/Core>
#include <Eigen/LU>

namespace mmdetection3d_tracker
{

class ConstantVelocityKalman
{
public:
  void init(double px, double py)
  {
    x_ << px, py, 0.0, 0.0;
    P_.setIdentity();
    P_(0, 0) = P_(1, 1) = 0.25;
    P_(2, 2) = P_(3, 3) = 1.0;
    initialized_ = true;
  }

  void predict(double dt, double q)
  {
    if (!initialized_ || dt <= 0.0) {
      return;
    }
    Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
    F(0, 2) = dt;
    F(1, 3) = dt;
    x_ = F * x_;

    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;
    Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
    Q(0, 0) = Q(1, 1) = q * dt4 / 4.0;
    Q(0, 2) = Q(2, 0) = q * dt3 / 2.0;
    Q(1, 3) = Q(3, 1) = q * dt3 / 2.0;
    Q(2, 2) = Q(3, 3) = q * dt2;
    P_ = F * P_ * F.transpose() + Q;
  }

  void update(double zx, double zy, double r)
  {
    if (!initialized_) {
      init(zx, zy);
      return;
    }
    Eigen::Matrix<double, 2, 4> H = Eigen::Matrix<double, 2, 4>::Zero();
    H(0, 0) = 1.0;
    H(1, 1) = 1.0;
    const Eigen::Vector2d z(zx, zy);
    const Eigen::Vector2d y = z - H * x_;
    const Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * r;
    const Eigen::Matrix2d S = H * P_ * H.transpose() + R;
    const Eigen::Matrix<double, 4, 2> K = P_ * H.transpose() * S.inverse();
    x_ += K * y;
    P_ = (Eigen::Matrix4d::Identity() - K * H) * P_;
  }

  bool initialized() const { return initialized_; }
  Eigen::Vector2d position() const { return x_.head<2>(); }
  Eigen::Vector2d velocity() const { return x_.tail<2>(); }
  double speed() const { return velocity().norm(); }

private:
  Eigen::Vector4d x_{Eigen::Vector4d::Zero()};
  Eigen::Matrix4d P_{Eigen::Matrix4d::Identity()};
  bool initialized_{false};
};

}  // namespace mmdetection3d_tracker

#endif  // MMDETECTION3D_TRACKER__KALMAN_HPP_
