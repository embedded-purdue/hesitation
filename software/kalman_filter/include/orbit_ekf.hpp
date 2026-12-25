// orbit_ekf.hpp
#pragma once
#include <Eigen/Dense>

class OrbitEKF {
  public:
    using Vec6 = Eigen::Matrix<double, 6, 1>;
    using Mat6 = Eigen::Matrix<double, 6, 6>;

    OrbitEKF(const Vec6& x0, const Mat6& P0, const Mat6& Q, double sigma_pos);

    void predict(double dt);
    void update_position(const Eigen::Vector3d& r_meas);

    const Vec6& x() const {
        return x_;
    }

  private:
    static constexpr double kMu = 3.986004418e14; // m^3/s^2
    Vec6 x_;
    Mat6 P_, Q_;
    double sigma_pos_;
};
