#include <cstdio>
#include <random>
#include "mekf.hpp"
#include "quat_utils.hpp"
#include "sensor_models.hpp"

int main() {
    std::mt19937 rng(42);
    std::normal_distribution<double> n01(0.0, 1.0);

    const double dt = 0.01, sigma_v = 1e-3, sigma_u = 1e-5, sigma_z = 0.01;
    const Vec3 w_true{0.02, -0.01, 0.03};
    const Vec3 b_true{0.005, -0.003, 0.002};
    const Vec3 r1{1, 0, 0}, r2{0, 0, 1};

    Quat q_true{1, 0, 0, 0};
    // Start with ~5 deg error
    Quat q0 = (q_true * quat_exp({0.05, -0.04, 0.03})).normalized();

    MEKF::Mat6 P0        = MEKF::Mat6::Zero();
    P0.block<3, 3>(0, 0) = 0.1 * 0.1 * Eigen::Matrix3d::Identity();
    P0.block<3, 3>(3, 3) = 0.01 * 0.01 * Eigen::Matrix3d::Identity();

    MEKF mekf(q0, Vec3{0, 0, 0}, P0, {sigma_v, sigma_u});

    for (int k = 1; k <= 12000; ++k) {
        q_true = (q_true * quat_exp(w_true * dt)).normalized();

        Vec3 gyro =
            w_true + b_true + Vec3{n01(rng), n01(rng), n01(rng)} * (sigma_v / std::sqrt(dt));
        mekf.predict(gyro, dt);

        if (k % 10 == 0) {
            for (const Vec3& r : {r1, r2}) {
                Vec3 z = vector_sensor(q_true, r) + Vec3{n01(rng), n01(rng), n01(rng)} * sigma_z;
                mekf.update_vector(z.normalized(), r, sigma_z);
            }
        }
    }

    const double err_deg = quat_angle(q_true, mekf.q()) * 180.0 / M_PI;
    const Vec3 b         = mekf.bias();
    std::printf("attitude err: %.4f deg, bias est: [%.4f %.4f %.4f]\n", err_deg, b.x, b.y, b.z);
    return err_deg < 0.5 ? 0 : 1;
}
