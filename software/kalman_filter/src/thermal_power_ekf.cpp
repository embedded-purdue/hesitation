// thermal_power_ekf.cpp
#include "thermal_power_ekf.hpp"

ThermalPowerEKF::ThermalPowerEKF(const Vec2& x0, const Mat2& P0, const Mat2& Q, const Mat2& R)
    : x_(x0), P_(P0), Q_(Q), R_(R) {}

ThermalPowerEKF::Vec2 ThermalPowerEKF::f(const Vec2& x, const Eigen::Vector2d& u, double dt) const {
    // TODO: real thermal/power model
    Vec2 xn = x;
    xn(0) += dt * (0.01 * u(0) - 0.02 * (x(0) - 280.0)); // T
    xn(1) += dt * (-1e-4 * u(1) + 5e-5 * u(0));          // SOC
    return xn;
}

ThermalPowerEKF::Mat2 ThermalPowerEKF::jacobian_f(const Vec2&, const Eigen::Vector2d&,
                                                  double dt) const {
    Mat2 F = Mat2::Identity();
    F(0, 0) -= 0.02 * dt; // TODO: derive from f
    return F;
}

void ThermalPowerEKF::predict(const Eigen::Vector2d& u, double dt) {
    const Mat2 F = jacobian_f(x_, u, dt);
    x_           = f(x_, u, dt);
    P_           = F * P_ * F.transpose() + Q_;
}

void ThermalPowerEKF::update(const Vec2& z) {
    const Mat2 H = Mat2::Identity();
    const Mat2 K = P_ * H.transpose() * (H * P_ * H.transpose() + R_).inverse();
    x_ += K * (z - H * x_);
    const Mat2 IKH = Mat2::Identity() - K * H;
    P_             = IKH * P_ * IKH.transpose() + K * R_ * K.transpose();
}
