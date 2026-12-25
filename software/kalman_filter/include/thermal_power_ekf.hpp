// thermal_power_ekf.hpp
#pragma once
#include <Eigen/Dense>

class ThermalPowerEKF {
  public:
    using Vec2 = Eigen::Vector2d;
    using Mat2 = Eigen::Matrix2d;

    ThermalPowerEKF(const Vec2& x0, const Mat2& P0, const Mat2& Q, const Mat2& R);

    // u = [P_solar_in, P_load]
    void predict(const Eigen::Vector2d& u, double dt);
    void update(const Vec2& z); // measures [T, SOC]

    const Vec2& x() const {
        return x_;
    }

  private:
    Vec2 f(const Vec2& x, const Eigen::Vector2d& u, double dt) const;
    Mat2 jacobian_f(const Vec2& x, const Eigen::Vector2d& u, double dt) const;

    Vec2 x_;
    Mat2 P_, Q_, R_;
};
