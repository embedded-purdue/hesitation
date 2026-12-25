// sensor_models.cpp
#include "sensor_models.hpp"
#include "quat_utils.hpp"

Vec3 vector_sensor(const Quat& q, const Vec3& r) {
    return from_eigen(rotmat(q).transpose() * to_eigen(r));
}
