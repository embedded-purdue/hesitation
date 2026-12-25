// orbit_ekf.cpp
#include "orbit_ekf.hpp"

OrbitEKF::OrbitEKF(const Vec6& x0, const Mat6& P0, const Mat6& Q, double sigma_pos)
    : x_(x0), P_(P0), Q_(Q), sigma_pos_(sigma_pos) {}

static OrbitEKF::Vec6 deriv(const OrbitEKF::Vec6& x, double mu) {
    const Eigen::Vector3d r = x.head<3>(), v = x.tail<3>();
    OrbitEKF::Vec6 d;
    d << v, -mu / std::pow(r.norm(), 3) * r;
    return d;
}

void OrbitEKF::predict(double dt) {
    const Eigen::Vector3d r = x_.head<3>();
    const double rn         = r.norm();
    const Eigen::Matrix3d G =
        kMu / std::pow(rn, 3) * (3.0 * r * r.transpose() / (rn * rn) - Eigen::Matrix3d::Identity());

    Mat6 F = Mat6::Zero();
    F.block<3, 3>(0, 3).setIdentity();
    F.block<3, 3>(3, 0) = G;
    const Mat6 Phi      = Mat6::Identity() + F * dt; // TODO: higher-order / matrix exp

    // RK4 for the nominal state
    const Vec6 k1 = deriv(x_, kMu);
    const Vec6 k2 = deriv(x_ + 0.5 * dt * k1, kMu);
    const Vec6 k3 = deriv(x_ + 0.5 * dt * k2, kMu);
    const Vec6 k4 = deriv(x_ + dt * k3, kMu);
    x_ += dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4);

    P_ = Phi * P_ * Phi.transpose() + Q_;
}

void OrbitEKF::update_position(const Eigen::Vector3d& r_meas) {
    Eigen::Matrix<double, 3, 6> H = Eigen::Matrix<double, 3, 6>::Zero();
    H.block<3, 3>(0, 0).setIdentity();
    const Eigen::Matrix3d R = sigma_pos_ * sigma_pos_ * Eigen::Matrix3d::Identity();
    const Eigen::Matrix<double, 6, 3> K =
        P_ * H.transpose() * (H * P_ * H.transpose() + R).inverse();
    x_ += K * (r_meas - H * x_);
    const Mat6 IKH = Mat6::Identity() - K * H;
    P_             = IKH * P_ * IKH.transpose() + K * R * K.transpose();
}
