#pragma once
#include <cmath>
#include "vec3.hpp"

// Hamilton convention, scalar-first.
struct Quat {
    double w{1}, x{0}, y{0}, z{0};

    Vec3 vec() const {
        return {x, y, z};
    }
    Quat conj() const {
        return {w, -x, -y, -z};
    }
    double norm() const {
        return std::sqrt(w * w + x * x + y * y + z * z);
    }
    Quat normalized() const {
        double n = norm();
        return {w / n, x / n, y / n, z / n};
    }
};

inline Quat operator*(const Quat& a, const Quat& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
