#pragma once
#include <Eigen/Dense>
#include "quat.hpp"
#include "vec3.hpp"

inline Eigen::Vector3d to_eigen(const Vec3& v) {
    return {v.x, v.y, v.z};
}
inline Vec3 from_eigen(const Eigen::Vector3d& v) {
    return {v.x(), v.y(), v.z()};
}

// [v]_x
inline Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
    Eigen::Matrix3d S;
    S << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
    return S;
}

// Rotation vector -> unit quaternion
inline Quat quat_exp(const Vec3& phi) {
    const double a = phi.norm();
    if (a < 1e-9)
        return Quat{1.0, 0.5 * phi.x, 0.5 * phi.y, 0.5 * phi.z}.normalized();
    const double s = std::sin(0.5 * a) / a;
    return {std::cos(0.5 * a), s * phi.x, s * phi.y, s * phi.z};
}

// R(q): body -> inertial
inline Eigen::Matrix3d rotmat(const Quat& q) {
    const Eigen::Vector3d v = to_eigen(q.vec());
    return (q.w * q.w - v.squaredNorm()) * Eigen::Matrix3d::Identity() + 2.0 * v * v.transpose() +
           2.0 * q.w * skew(v);
}

// Angle between two attitudes [rad]
inline double quat_angle(const Quat& a, const Quat& b) {
    const Quat d = a.conj() * b;
    return 2.0 * std::acos(std::min(1.0, std::abs(d.w)));
}
