#pragma once
#include <Eigen/Dense>
#include "quat.hpp"
#include "vec3.hpp"

class MEKF {
  public:
    using Mat6 = Eigen::Matrix<double, 6, 6>;

    struct Params {
        double sigma_v; // gyro white noise   [rad/s/sqrt(Hz)]
        double sigma_u; // bias random walk   [rad/s^2/sqrt(Hz)]
    };

    MEKF(const Quat& q0, const Vec3& b0, const Mat6& P0, const Params& p);

    void predict(const Vec3& gyro, double dt);
    //
    // z_body: measured unit vector in body frame, r_inertial: known reference
    void update_vector(const Vec3& z_body, const Vec3& r_inertial, double sigma);

    const Quat& q() const {
        return q_;
    }
    const Vec3& bias() const {
        return b_;
    }
    const Mat6& P() const {
        return P_;
    }

  private:
    Quat q_;
    Vec3 b_;
    Mat6 P_;
    Params p_;
};
