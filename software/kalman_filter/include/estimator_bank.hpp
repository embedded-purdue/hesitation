// estimator_bank.hpp
#pragma once
#include "mekf.hpp"
#include "orbit_ekf.hpp"
#include "scalar_kf.hpp"
#include "thermal_power_ekf.hpp"

struct EstimatorBank {
    MEKF attitude;
    OrbitEKF orbit;
    ThermalPowerEKF thermal_power;
    ScalarKF clock_bias; // e.g. onboard clock offset

    void predict(const Vec3& gyro, const Eigen::Vector2d& tp_input, double dt);
};
