// Small vector, angle and camera-geometry helpers.  World axes are NED.
#pragma once

#include <algorithm>
#include <cmath>

#include "dragon_core.h"

namespace dragon {

constexpr double kPi = 3.14159265358979323846;
constexpr double kNever = -1e18;       // a time before every one that is accepted: the caller's clock may start anywhere, also below zero

constexpr double deg(double d) { return d * kPi / 180.0; }
inline double sq(double x) { return x * x; }
inline double clamp(double x, double lo, double hi) { return std::max(lo, std::min(hi, x)); }
inline double sign(double x) { return x < 0 ? -1.0 : 1.0; }

// False for NaN, inf and values too large to be meant seriously.
inline bool sane(double x, double limit) { return std::fabs(x) <= limit; }

// Wraps to (-pi, pi].
inline double wrap(double a) {
    a = std::remainder(a, 2 * kPi);
    return a <= -kPi ? a + 2 * kPi : a;
}

struct Vec2 { double x, y; };
inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(double s, Vec2 a) { return {s * a.x, s * a.y}; }
inline double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline double norm(Vec2 a) { return std::hypot(a.x, a.y); }

using Vec3 = dr_vec3;
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(double s, Vec3 a) { return {s * a.x, s * a.y, s * a.z}; }
inline double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double norm(Vec3 a) { return std::sqrt(dot(a, a)); }
inline double elevation_of(Vec3 d) { return std::atan2(-d.z, std::hypot(d.x, d.y)); }

// Position and attitude of the camera at one instant.
struct CameraPose {
    Vec3 pos{};
    double az = 0, el = 0, roll = 0;
    double az_rate = 0, el_rate = 0;
    Vec3 f{}, r{}, d{};  // optical axis, image right, image down

    void set_axes() {
        const double ce = std::cos(el), se = std::sin(el), ca = std::cos(az), sa = std::sin(az);
        const double cr = std::cos(roll), sr = std::sin(roll);
        const Vec3 r0{-sa, ca, 0}, d0{se * ca, se * sa, ce};
        f = {ce * ca, ce * sa, -se};
        r = cr * r0 + sr * d0;
        d = cr * d0 - sr * r0;
    }
};

// Axes of a body with the given attitude: turn() gives world components.
struct Axes {
    Vec3 x, y, z;  // forward, right, down
    Axes(double roll, double pitch, double yaw) {
        const double cr = std::cos(roll), sr = std::sin(roll), cp = std::cos(pitch), sp = std::sin(pitch), ca = std::cos(yaw), sa = std::sin(yaw);
        x = {cp * ca, cp * sa, -sp};
        y = {sr * sp * ca - cr * sa, sr * sp * sa + cr * ca, sr * cp};
        z = {cr * sp * ca + sr * sa, cr * sp * sa - sr * ca, cr * cp};
    }
    Vec3 turn(Vec3 p) const { return p.x * x + p.y * y + p.z * z; }
};

// Tilt of the cradle relative to the airframe that gives a world elevation, for a tilt axis across the vehicle.
inline double cradle_tilt(double roll, double pitch, double el) {
    const double a = std::sin(pitch), b = std::cos(pitch) * std::cos(roll), n = std::hypot(a, b);
    return n < 1e-6 ? 0.0 : std::asin(clamp(std::sin(el) / n, -1, 1)) - std::atan2(a, b);
}

// The other way round: world elevation that a tilt of the cradle gives.
inline double cradle_elevation(double roll, double pitch, double tilt) {
    const double a = std::sin(pitch), b = std::cos(pitch) * std::cos(roll);
    return std::asin(clamp(std::hypot(a, b) * std::sin(clamp(tilt + std::atan2(a, b), -kPi / 2, kPi / 2)), -1, 1));
}

// Azimuth of the optical axis of a tilt-only cradle.  Equals the vehicle yaw only while the vehicle does not bank.  The camera's right-hand
// axis is that of the vehicle, and the camera's own roll says how it lies when the picture is taken.  The vehicle's attitude, which comes
// late and from another clock, has only a small part in it; without the camera's roll its errors would come out 2 to 3 times as large
// when the camera looks down steeply.
inline double camera_azimuth(double roll, double pitch, double yaw, double el, double camera_roll) {
    return wrap(yaw - std::atan2(std::sin(pitch) * std::sin(roll), std::cos(roll)) + std::atan2(std::sin(el) * std::sin(camera_roll), std::cos(camera_roll)));
}

// Level camera attitude that puts a target (bearing, elevation) at tangent coordinates (fx, fy) in the image.
struct Aim { double az, el; };
inline Aim aim_for(double bearing, double target_el, double fx, double fy) {
    const double s = std::sin(target_el) * std::sqrt((1 + fx * fx + fy * fy) / (1 + fy * fy));
    const double el = std::asin(clamp(s, -1, 1)) + std::atan(fy);
    return {wrap(bearing - std::atan2(fx, std::cos(el) + fy * std::sin(el))), el};
}

// 1-sigma in the worst direction, from a covariance in two dimensions.
inline double worst_sigma(double xx, double xy, double yy) { return std::sqrt(0.5 * (xx + yy) + std::hypot(0.5 * (xx - yy), xy)); }

// Proportional law whose braking demand never exceeds accel: speed at which an error may be closed.
inline double braking_speed(double error, double gain, double accel) {
    const double e = std::fabs(error), linear = accel / (gain * gain);
    return sign(error) * (e <= linear ? gain * e : std::sqrt(2 * accel * (e - 0.5 * linear)));
}

// Keeps going the same way round when an angle error is close to 180 deg, where noise would flip the sign.
inline double steady_turn(double error, int& direction) {
    if (direction != 0 && std::fabs(error) > deg(150) && sign(error) != direction) error += direction * 2 * kPi;
    direction = std::fabs(error) > deg(90) ? static_cast<int>(sign(error)) : 0;
    return error;
}

constexpr double kUnderneath = 0.8;     // m, whoever is this near to the point below the vehicle may stand in the beam of the rangefinder

inline double distance_to_segment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = b - a, ap = p - a;
    const double len = dot(ab, ab);
    return norm(ap - (len > 1e-12 ? clamp(dot(ap, ab) / len, 0, 1) : 0.0) * ab);
}

constexpr int kMaxOthers = 12;       // people besides the subject who are followed at the same time

// One of them, as far as the planner has to know them.
struct Bystander {
    Vec2 pos, vel;        // NED, at the time of the step
    double var[3];        // xx, xy, yy of the place
    double error;         // m by which they may be nearer than that, because nobody knows how tall they are
    bool seen;            // a moment ago
};

}  // namespace dragon
