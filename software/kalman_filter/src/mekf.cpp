#include "mekf.hpp"
#include "quat_utils.hpp"

MEKF::MEKF(const Quat& q0, const Vec3& b0, const Mat6& P0, const Params& p)
    : q_(q0.normalized()), b_(b0), P_(P0), p_(p) {}

void MEKF::predict(const Vec3& gyro, double dt) {
    const Vec3 w  = gyro - b_;
    const Quat dq = quat_exp(w * dt);

    Mat6 Phi              = Mat6::Identity();
    Phi.block<3, 3>(0, 0) = rotmat(dq).transpose();
    Phi.block<3, 3>(0, 3) = -dt * Eigen::Matrix3d::Identity();

    Mat6 Q              = Mat6::Zero();
    Q.block<3, 3>(0, 0) = p_.sigma_v * p_.sigma_v * dt * Eigen::Matrix3d::Identity();
    Q.block<3, 3>(3, 3) = p_.sigma_u * p_.sigma_u * dt * Eigen::Matrix3d::Identity();

    q_ = (q_ * dq).normalized();
    P_ = Phi * P_ * Phi.transpose() + Q;
}

void MEKF::update_vector(const Vec3& z_body, const Vec3& r_inertial, double sigma) {
    const Eigen::Matrix3d A      = rotmat(q_).transpose(); // inertial -> body
    const Eigen::Vector3d z_pred = A * to_eigen(r_inertial);

    Eigen::Matrix<double, 3, 6> H = Eigen::Matrix<double, 3, 6>::Zero();
    H.block<3, 3>(0, 0)           = skew(z_pred);

    const Eigen::Matrix3d R             = sigma * sigma * Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d S             = H * P_ * H.transpose() + R;
    const Eigen::Matrix<double, 6, 3> K = P_ * H.transpose() * S.inverse();

    const Eigen::Matrix<double, 6, 1> dx = K * (to_eigen(z_body) - z_pred);

    // Joseph form
    const Mat6 IKH = Mat6::Identity() - K * H;
    P_             = IKH * P_ * IKH.transpose() + K * R * K.transpose();

    // Reset: fold error state into the nominal state
    q_ = (q_ * quat_exp(from_eigen(dx.head<3>()))).normalized();
    b_ = b_ + from_eigen(dx.tail<3>());
}
