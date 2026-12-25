#include "scalar_kf.hpp"

ScalarKF::ScalarKF(double x0, double P0, double F, double B, double H, double Q, double R)
    : x_(x0), P_(P0), F_(F), B_(B), H_(H), Q_(Q), R_(R) {}

void ScalarKF::predict(double u) {
    x_ = F_ * x_ + B_ * u;
    P_ = F_ * P_ * F_ + Q_;
}

void ScalarKF::update(double z) {
    const double S = H_ * P_ * H_ + R_;
    const double K = P_ * H_ / S;
    x_ += K * (z - H_ * x_);
    P_ = (1.0 - K * H_) * P_ * (1.0 - K * H_) + K * R_ * K; // Joseph form
}
