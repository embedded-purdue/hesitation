// sensor_models.hpp
#pragma once
#include "quat.hpp"
#include "vec3.hpp"

// Ideal vector sensor: unit reference vector seen in body frame
Vec3 vector_sensor(const Quat& q_body_to_inertial, const Vec3& r_inertial);
