// estimator_bank.cpp
#include "estimator_bank.hpp"

void EstimatorBank::predict(const Vec3& gyro, const Eigen::Vector2d& tp_input, double dt) {
    attitude.predict(gyro, dt);
    orbit.predict(dt);
    thermal_power.predict(tp_input, dt);
    clock_bias.predict();
}
