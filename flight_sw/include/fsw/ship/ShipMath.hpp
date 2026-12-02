#pragma once

// Small vector and quaternion math shared by the 10 km flight software modules (fsw/ship).
// SHARED CONTRACT: frozen while the modules are built in parallel.
//
// Conventions (the same as the hop):
//  - World frame: the target frame, local East-North-Up tangent at the landing target, z up.
//  - Body frame: +z along the vehicle axis toward the nose, +x toward the belly (windward side),
//    +y toward the left flaps. Right handed.
//  - A quaternion (w, x, y, z) rotates body vectors into the world frame (Hamilton product).
//  - Angles in radians, rates in rad/s.
// The hop flight computer keeps its own private copies; nothing here is used by it.

#include <algorithm>
#include <cmath>

namespace fsw::ship {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;  // [rad/deg]

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator-(const Vec3& a) { return {-a.x, -a.y, -a.z}; }
inline Vec3 operator*(double s, const Vec3& a) { return {s * a.x, s * a.y, s * a.z}; }
inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
inline Vec3 vec3(const double (&v)[3]) { return {v[0], v[1], v[2]}; }

// Body to world rotation.
struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline Quat operator*(const Quat& a, const Quat& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
inline Quat conjugate(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }
inline Quat normalized(const Quat& q) {
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (n <= 1e-12) {
        return {};
    }
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}
// Body vector to world.
inline Vec3 rotate(const Quat& q, const Vec3& v) {
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 t = 2.0 * cross(u, v);
    return v + q.w * t + cross(u, t);
}
// World vector to body.
inline Vec3 rotateInverse(const Quat& q, const Vec3& v) { return rotate(conjugate(q), v); }
// Rotation by `angle` [rad] about a unit axis.
inline Quat fromAxisAngle(const Vec3& unitAxis, double angle) {
    const double s = std::sin(0.5 * angle);
    return {std::cos(0.5 * angle), s * unitAxis.x, s * unitAxis.y, s * unitAxis.z};
}
// Shortest rotation vector of q [rad] (axis times angle, angle in [0, pi]).
inline Vec3 rotationVector(const Quat& qIn) {
    Quat q = normalized(qIn);
    if (q.w < 0.0) {
        q = {-q.w, -q.x, -q.y, -q.z};
    }
    const double s = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    if (s <= 1e-12) {
        return {};
    }
    const double scale = 2.0 * std::atan2(s, std::min(1.0, q.w)) / s;
    return {scale * q.x, scale * q.y, scale * q.z};
}
// Attitude error in BODY axes: the rotation that takes the current attitude to the target.
// A positive component needs a positive body torque. (The hop uses the opposite sign.)
inline Vec3 attitudeError(const Quat& current, const Quat& target) {
    return rotationVector(conjugate(current) * target);
}
// Attitude after rotating at the body rate `rate` [rad/s] for dt [s].
inline Quat integrateBodyRate(const Quat& q, const Vec3& rate, double dt) {
    const double magnitude = norm(rate);
    if (magnitude <= 1e-12 || dt <= 0.0) {
        return q;
    }
    return normalized(q * fromAxisAngle((1.0 / magnitude) * rate, magnitude * dt));
}

// Attitude reference of the 10 km flight: R = Rz(heading) Ry(beta) Rz(roll), right-handed rotations.
//  heading [rad]: about world up, ENU math convention (0 = the nose leans east, +pi/2 = north;
//                 NOT a compass heading). With roll = 0 and beta = 0, body +x points along heading.
//  beta    [rad]: tilt of the nose from vertical toward `heading`. 0 upright, pi/2 horizontal
//                 with the belly (body +x) down.
//  roll    [rad]: about the vehicle axis.
// In the belly flop with the nose theta [rad] below the horizon, beta = pi/2 + theta.
// A positive pitch rate (body +y) increases beta at roll = 0.
inline Quat attitudeFromHeadingBetaRoll(double heading, double beta, double roll) {
    return fromAxisAngle({0.0, 0.0, 1.0}, heading) * fromAxisAngle({0.0, 1.0, 0.0}, beta) *
           fromAxisAngle({0.0, 0.0, 1.0}, roll);
}
// Angle between the vehicle axis (body +z) and world up [rad].
inline double tiltAngle(const Quat& q) {
    return std::acos(std::clamp(rotate(q, {0.0, 0.0, 1.0}).z, -1.0, 1.0));
}

}  // namespace fsw::ship
